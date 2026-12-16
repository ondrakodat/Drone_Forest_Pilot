"""Draft and track exploration goals from fresh localization and occupancy."""

from dataclasses import fields
from functools import partial
from math import atan2, cos, dist, isfinite, sin, sqrt
from time import time_ns

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Pose, PoseStamped, PoseWithCovarianceStamped, Quaternion, Vector3
from nav_msgs.msg import Path
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import ColorRGBA, Header
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from forestpilot_exploration.frontiers import SearchSettings, choose_observation, frontier_geometry
from forestpilot_exploration.mission import ACTIVE, Mission
from forestpilot_health.relay import SECOND_NS, is_unit_quaternion, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import ExplorationFeedback, ExplorationTarget, InputStatus, OccupancyGrid3D
from forestpilot_interfaces.msg import MissionStatus as State
from forestpilot_mapping.clearance import vehicle_padding
from forestpilot_mapping.snapshot import OccupancySnapshot, occupancy_message

TERMINAL = {State.COMPLETED, State.FAILED, State.ABORTED}
POSE_EARLY_WINDOW_NS = 50_000_000


def point(position):
    return Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))


def position_of(message):
    location = message.pose.pose.position
    return location.x, location.y, location.z


def heading_of(message):
    q = message.pose.pose.orientation
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__("frontier_explorer")
        self.frame = self.declare_parameter("map_frame", "odom").value
        if not self.frame or self.frame.startswith("/"):
            raise ValueError("map_frame must be nonempty and have no leading slash")
        defaults = SearchSettings()
        options = {}
        for field in fields(defaults):
            default = getattr(defaults, field.name)
            options[field.name] = self.declare_parameter(field.name, list(default) if isinstance(default, tuple) else default).value
        self.settings = SearchSettings(**options)
        self.dimensions = self.declare_parameter("vehicle_dimensions_m", [0.66, 0.66, 0.72]).value
        self.margin = self.declare_parameter("safety_margin_m", 0.10).value
        self.uncertainty = self.declare_parameter("uncertainty_m", 0.05).value
        vehicle_padding(self.dimensions, self.margin, self.uncertainty)
        self.position_stddev = self.positive_parameter("max_position_stddev_m", 0.25)
        self.attitude_stddev = self.positive_parameter("max_attitude_stddev_rad", 0.35)
        self.goal_tolerance = self.positive_parameter("goal_tolerance_m", 0.25)
        self.heading_tolerance = self.positive_parameter("heading_tolerance_rad", 0.25)
        self.progress_distance = self.positive_parameter("progress_distance_m", 0.15)
        self.max_age = round(seconds_parameter(self, "max_age_sec", 1.0) * SECOND_NS)
        self.stagnation = round(seconds_parameter(self, "stagnation_sec", 30.0) * SECOND_NS)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.mission = Mission()
        self.map = self.pose = self.health = self.pending_pose = self.pending_health = None
        self.map_frontiers = None
        self.last_revision = 0
        self.target_counter = 0
        self.selection = None
        self.selected_revision = 0
        self.resume_when_ready = False
        self.clock_reset_pending = False
        self.excluded = set()
        self.reset_statistics(0)
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.reset_epoch,
        )
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goals = self.create_publisher(ExplorationTarget, "exploration/target", qos)
        self.paths = self.create_publisher(Path, "exploration/preview_path", qos)
        self.markers = self.create_publisher(MarkerArray, "exploration/frontiers", qos)
        self.status = self.create_publisher(State, "exploration/status", qos)
        self.summary = self.create_publisher(DiagnosticArray, "exploration/summary", qos)
        self.create_subscription(OccupancyGrid3D, "mapping/occupancy", self.receive_map, qos, raw=True)
        self.create_subscription(PoseWithCovarianceStamped, "localization/pose", self.receive_pose, qos_profile_sensor_data)
        self.create_subscription(InputStatus, "health/localization", self.receive_health, 5)
        self.create_subscription(ExplorationFeedback, "exploration/feedback", self.receive_feedback, 5)
        for command in ("start", "pause", "abort", "reset"):
            self.create_service(Trigger, "exploration/" + command, partial(self.command, command))
        self.create_timer(seconds_parameter(self, "update_period_sec", 0.3), self.update, clock=self.steady)
        self.clear_target()
        self.publish_status("waiting for a mission start")

    def positive_parameter(self, name, default):
        value = self.declare_parameter(name, default).value
        if not isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
        return value

    def reset_statistics(self, steady_now):
        self.started_at = self.last_progress = steady_now
        self.best_distance = float("inf")
        self.max_observed = self.unavailable = 0
        self.selections = self.reached = self.replans = 0

    def header(self):
        return Header(frame_id=self.frame, stamp=self.get_clock().now().to_msg())

    def reset_epoch(self, _):
        self.map = self.pose = self.health = self.pending_pose = self.pending_health = None
        self.map_frontiers = None
        self.excluded.clear()
        self.max_observed = 0
        self.clock_reset_pending = True

    def receive_map(self, data):
        try:
            msg = occupancy_message(data)
            if msg.revision <= self.last_revision:
                return
            snapshot = OccupancySnapshot(msg)
            if snapshot.frame != self.frame:
                raise ValueError(f"expected map frame {self.frame}")
            if self.map is not None and snapshot.observed_count and snapshot.stamp < self.map[0].stamp:
                raise ValueError("occupancy time regressed within the current clock epoch")
        except ValueError as error:
            self.map = None
            self.map_frontiers = None
            self.get_logger().warning(f"exploration map rejected: {error}", throttle_duration_sec=5.0)
            return
        if self.map is None or not snapshot.same_cells(self.map[0]):
            self.excluded.clear()
            self.map_frontiers = None
        self.map = (snapshot, self.steady.now().nanoseconds)
        self.last_revision = snapshot.revision
        if (self.mission.state in (State.TARGET_SELECTED, State.NAVIGATING)
                and self.settings.max_observation_distance_m > 0):
            self.advance(on_map=True)

    def receive_pose(self, msg):
        now = self.get_clock().now().nanoseconds
        self.activate_pose(now)
        received = msg, self.steady.now().nanoseconds
        stamp = stamp_ns(msg.header.stamp)
        if 0 < stamp - now <= POSE_EARLY_WINDOW_NS and msg.header.frame_id == self.frame:
            try:
                self.pose_sigma(msg)
            except ValueError:
                pass
            else:
                self.pending_pose = stamp, received
                return
        self.pose = received
        self.pending_pose = None

    def activate_pose(self, now):
        if self.pending_pose is not None and self.pending_pose[0] <= now:
            self.pose = self.pending_pose[1]
            self.pending_pose = None

    def receive_health(self, msg):
        if msg.input_name != "localization":
            return
        now = self.get_clock().now().nanoseconds
        self.activate_health(now)
        received = msg, self.steady.now().nanoseconds
        report_stamp = stamp_ns(msg.header.stamp)
        sample_stamp = stamp_ns(msg.last_valid_stamp)
        ready_at = max(report_stamp, sample_stamp)
        if msg.state == InputStatus.VALID and report_stamp > 0 and sample_stamp > 0 and ready_at > now:
            self.pending_health = ready_at, received
        else:
            self.health = received
            self.pending_health = None

    def activate_health(self, now):
        if self.pending_health is not None and self.pending_health[0] <= now:
            self.health = self.pending_health[1]
            self.pending_health = None

    def timestamp_issue(self, stamp, receipt, now, steady_now):
        if stamp <= 0:
            return "has an invalid ROS timestamp"
        if stamp > now:
            return "has a future ROS timestamp"
        if now - stamp > self.max_age:
            return "expired on the ROS clock"
        if steady_now - receipt > self.max_age:
            return "exceeded the receipt timeout"
        return ""

    def inputs(self, now, steady_now):
        self.activate_pose(now)
        self.activate_health(now)
        if self.map is None:
            return None, "occupancy map is missing"
        if self.pose is None:
            if self.pending_pose is not None:
                return None, "localization pose has a future ROS timestamp"
            return None, "localization pose is missing"
        if self.health is None:
            if self.pending_health is not None:
                return None, "localization health report has a future ROS timestamp"
            return None, "localization health report is missing"
        snapshot, map_at = self.map
        pose, pose_at = self.pose
        health, health_at = self.health
        if not snapshot.observed_count:
            return None, "occupancy map has no observed cells"
        if pose.header.frame_id != self.frame:
            return None, "localization pose is in the wrong frame"
        if health.state != InputStatus.VALID:
            return None, f"localization health is invalid ({health.detail or health.state})"
        for source, stamp, received in (
            ("occupancy map", snapshot.stamp, map_at),
            ("localization pose", stamp_ns(pose.header.stamp), pose_at),
            ("localization health report", stamp_ns(health.header.stamp), health_at),
            ("last valid localization sample", stamp_ns(health.last_valid_stamp), health_at),
        ):
            issue = self.timestamp_issue(stamp, received, now, steady_now)
            if issue:
                return None, f"{source} {issue}"
        try:
            sigma = self.pose_sigma(pose)
        except ValueError as error:
            return None, str(error)
        padding = vehicle_padding(self.dimensions, self.margin, max(self.uncertainty, 2 * sigma))
        return (snapshot, pose, padding), ""

    def pose_sigma(self, pose):
        covariance = pose.pose.covariance[0::7]
        location = position_of(pose)
        if (not all(isfinite(value) and value >= 0 for value in covariance)
                or not all(isfinite(value) for value in location)
                or not is_unit_quaternion(pose.pose.pose.orientation)):
            raise ValueError("localization pose or covariance is invalid")
        sigma = sqrt(max(covariance[:3]))
        if sigma > self.position_stddev or sqrt(max(covariance[3:])) > self.attitude_stddev:
            raise ValueError("localization pose exceeds the uncertainty limit")
        return sigma

    def publish_status(self, detail):
        self.status.publish(State(header=self.header(), state=self.mission.state, target_id=self.mission.target_id, detail=detail))

    def clear_target(self):
        self.selection = None
        self.selected_revision = 0
        header = self.header()
        self.goals.publish(ExplorationTarget(goal=PoseStamped(header=header)))
        self.paths.publish(Path(header=header))

    def pause(self, detail, automatic):
        self.mission.transition(State.PAUSED)
        self.resume_when_ready = automatic
        self.clear_target()
        self.markers.publish(MarkerArray(markers=[Marker(header=self.header(), action=Marker.DELETEALL)]))
        self.publish_status(detail)

    def finish(self, state, detail):
        self.mission.transition(state)
        self.clear_target()
        self.publish_status(detail)
        header = self.header()
        self.markers.publish(MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)]))
        values = {
            "state": state, "targets_selected": self.selections, "targets_reached": self.reached,
            "replans": self.replans, "observed_voxels": self.max_observed, "frontiers_without_viewpoint": self.unavailable,
            "duration_sec": round((self.steady.now().nanoseconds - self.started_at) / SECOND_NS, 3),
        }
        self.summary.publish(DiagnosticArray(header=header, status=[DiagnosticStatus(
            level=DiagnosticStatus.OK if state == State.COMPLETED else DiagnosticStatus.WARN,
            name=self.get_fully_qualified_name(), message=detail,
            values=[KeyValue(key=name, value=str(value)) for name, value in values.items()],
        )]))

    def command(self, command, _, response):
        state = self.mission.state
        steady_now = self.steady.now().nanoseconds
        if command == "start" and state in (State.IDLE, State.PAUSED):
            if state == State.IDLE:
                self.reset_statistics(steady_now)
                self.excluded.clear()
            self.last_progress = steady_now
            self.resume_when_ready = False
            self.mission.transition(State.INITIALIZING)
            self.publish_status("waiting for a valid map and localization")
        elif command == "pause" and state in ACTIVE:
            self.pause("paused by operator", False)
        elif command == "pause" and state == State.PAUSED:
            self.resume_when_ready = False
            self.publish_status("paused by operator")
        elif command == "abort" and (state in ACTIVE or state == State.PAUSED):
            self.finish(State.ABORTED, "aborted by operator")
        elif command == "reset" and state in TERMINAL:
            self.mission.transition(State.IDLE)
            self.publish_status("waiting for a mission start")
        else:
            response.message = f"{command} is unavailable in mission state {state}"
            return response
        response.success = True
        response.message = f"mission state {self.mission.state}"
        return response

    def replan(self):
        self.mission.transition(State.REPLANNING)
        self.replans += 1
        self.clear_target()

    def receive_feedback(self, msg):
        state = self.mission.state
        if (state not in (State.TARGET_SELECTED, State.NAVIGATING) or not msg.target_id
                or msg.target_id != self.mission.target_id or msg.map_revision != self.selected_revision
                or self.map is None or msg.map_revision != self.map[0].revision or msg.header.frame_id != self.frame):
            return
        now = self.get_clock().now().nanoseconds
        steady_now = self.steady.now().nanoseconds
        if self.timestamp_issue(stamp_ns(msg.header.stamp), steady_now, now, steady_now):
            return
        inputs, _ = self.inputs(now, steady_now)
        if inputs is None:
            return
        _, pose, _ = inputs
        distance = dist(position_of(pose), self.selection.path[-1])
        if msg.state == ExplorationFeedback.STARTED and state == State.TARGET_SELECTED:
            self.mission.transition(State.NAVIGATING)
            self.best_distance = distance
            self.last_progress = steady_now
            self.publish_status("navigation feedback acknowledged the active target")
        elif msg.state == ExplorationFeedback.BLOCKED:
            self.excluded.add(self.selection.cell)
            self.replan()
            self.publish_status("navigation reported a blocked target")
        elif msg.state == ExplorationFeedback.REACHED and state == State.NAVIGATING and distance <= self.goal_tolerance:
            error = heading_of(pose) - self.selection.yaw
            if abs(atan2(sin(error), cos(error))) <= self.heading_tolerance:
                self.reached += 1
                self.last_progress = steady_now
                self.excluded.add(self.selection.cell)
                self.mission.transition(State.EXPLORING)
                self.clear_target()
                self.publish_status("observation pose reached")

    def publish_plan(self, snapshot, result):
        goal = result.observation
        header = self.header()
        boundary = Marker(
            header=header, ns="frontiers", type=Marker.SPHERE_LIST,
            scale=Vector3(x=0.6 * snapshot.resolution, y=0.6 * snapshot.resolution, z=0.6 * snapshot.resolution),
            color=ColorRGBA(r=0.2, g=0.92, b=0.53, a=0.95),
            points=[point(group.center) for group in result.frontiers],
        )
        arrow = Marker(header=header, ns="observation", type=Marker.ARROW, action=Marker.DELETE)
        if not boundary.points:
            boundary.action = Marker.DELETE
        if goal:
            pose = PoseStamped(header=header)
            pose.pose.position = point(goal.path[-1])
            pose.pose.orientation = Quaternion(z=sin(goal.yaw / 2), w=cos(goal.yaw / 2))
            self.goals.publish(ExplorationTarget(goal=pose, target_id=self.mission.target_id, map_revision=snapshot.revision))
            path = [PoseStamped(header=header, pose=Pose(position=point(position))) for position in goal.path[:-1]]
            self.paths.publish(Path(header=header, poses=[*path, pose]))
            arrow.action = Marker.ADD
            arrow.pose = pose.pose
            arrow.scale = Vector3(x=0.65, y=0.08, z=0.08)
            arrow.color = ColorRGBA(r=0.98, g=0.78, b=0.25, a=1.0)
        self.markers.publish(MarkerArray(markers=[boundary, arrow]))

    def update(self):
        self.advance()

    def advance(self, *, on_map=False):
        if self.clock_reset_pending:
            self.clock_reset_pending = False
            if self.mission.state in ACTIVE:
                self.pause("ROS clock reset", True)
        state = self.mission.state
        if state in TERMINAL or state == State.IDLE or (state == State.PAUSED and not self.resume_when_ready):
            return
        now = self.get_clock().now().nanoseconds
        steady_now = self.steady.now().nanoseconds
        current, issue = self.inputs(now, steady_now)
        if current is None:
            if not on_map and state not in (State.INITIALIZING, State.PAUSED):
                self.pause(issue, True)
            return
        if state == State.PAUSED:
            self.mission.transition(State.INITIALIZING)
        if self.mission.state == State.INITIALIZING:
            self.mission.transition(State.EXPLORING)
            self.last_progress = steady_now

        snapshot, pose, padding = current
        start = position_of(pose)
        if snapshot.observed_count > self.max_observed:
            self.max_observed = snapshot.observed_count
            self.last_progress = steady_now
        navigating = self.mission.state == State.NAVIGATING
        if navigating:
            distance = dist(start, self.selection.path[-1])
            if distance < self.best_distance - self.progress_distance:
                self.best_distance = distance
                self.last_progress = steady_now

        preferred = self.selection if self.mission.state in (State.TARGET_SELECTED, State.NAVIGATING) else None
        if self.map_frontiers is None:
            self.map_frontiers = frontier_geometry(snapshot)
        result = choose_observation(snapshot, start, padding, self.settings, self.excluded, preferred,
                                    navigating=navigating, heading=heading_of(pose), geometry=self.map_frontiers)
        steady_now = self.steady.now().nanoseconds
        _, issue = self.inputs(self.get_clock().now().nanoseconds, steady_now)
        if issue:
            self.pause(f"frontier search invalidated: {issue}", True)
            return
        if result.observation is None or result.observation.gain is not None:
            self.unavailable = result.unavailable
        if result.completed:
            if self.mission.state in (State.TARGET_SELECTED, State.NAVIGATING):
                self.replan()
            if self.mission.state == State.REPLANNING:
                self.mission.transition(State.EXPLORING)
            self.finish(State.COMPLETED, result.detail)
            return
        no_progress = steady_now - self.last_progress >= self.stagnation
        if no_progress and (self.mission.state == State.NAVIGATING or result.observation is None):
            self.finish(State.FAILED, f"exploration stagnated: {result.detail}")
            return
        goal = result.observation
        same = self.selection is not None and goal is not None and (
            self.selection.path[-1], self.selection.yaw) == (goal.path[-1], goal.yaw)
        if self.selection is not None and not same:
            self.replan()
        if goal is not None and not same:
            self.target_counter = max(time_ns(), self.target_counter + 1)
            self.mission.transition(State.TARGET_SELECTED, target_id=self.target_counter)
            self.selections += 1
        self.selection = goal
        self.selected_revision = snapshot.revision if goal else 0
        self.publish_plan(snapshot, result)
        detail = result.detail
        if goal and goal.gain is not None:
            detail += f" ({goal.distance_m:.2f} m, estimated gain {goal.gain} unknown cells)"
        elif goal:
            detail += f" ({goal.distance_m:.2f} m remaining)"
        self.publish_status(detail)


def main(args=None):
    run_node(FrontierExplorer, args)
