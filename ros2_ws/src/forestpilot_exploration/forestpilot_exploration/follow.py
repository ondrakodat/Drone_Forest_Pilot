"""Propose bounded approach goals from an explicitly selected position track."""

from math import atan2, cos, hypot, isfinite, sin

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Header

from forestpilot_health.relay import SECOND_NS, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import ExplorationTarget, InputStatus, OccupancyGrid3D, TrackedTarget
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import swept_clearance, vehicle_padding
from forestpilot_mapping.snapshot import OccupancySnapshot, occupancy_message


def xyz(point):
    return point.x, point.y, point.z


def approach(start, target, standoff, step, deadband):
    """Keep the current altitude and approach only from outside the stand-off."""
    if not all(isfinite(value) for value in (*start, *target)):
        return None
    dx, dy = target[0] - start[0], target[1] - start[1]
    distance = hypot(dx, dy)
    if not isfinite(distance) or distance <= standoff + deadband:
        return None
    fraction = min(step, distance - standoff) / distance
    return (start[0] + dx * fraction, start[1] + dy * fraction, start[2]), atan2(dy, dx)


class TargetFollower(Node):
    def __init__(self):
        super().__init__("target_follower")
        self.target_id = self.declare_parameter("target_id", 0).value
        self.frame = self.declare_parameter("map_frame", "odom").value
        self.base = self.declare_parameter("base_frame", "base_link").value
        self.standoff = self.declare_parameter("standoff_m", 3.0).value
        self.step = self.declare_parameter("max_goal_step_m", 1.0).value
        self.deadband = self.declare_parameter("deadband_m", 0.25).value
        self.padding = vehicle_padding(
            self.declare_parameter("vehicle_dimensions_m", [0.66, 0.66, 0.72]).value,
            self.declare_parameter("safety_margin_m", 0.10).value,
            self.declare_parameter("uncertainty_m", 0.05).value,
        )
        self.max_checks = self.declare_parameter("max_voxel_checks", 200_000).value
        if (self.target_id <= 0 or self.frame == self.base
                or any(not name or name.startswith("/") for name in (self.frame, self.base))
                or not all(isfinite(value) for value in (self.standoff, self.step, self.deadband))
                or self.standoff <= self.padding or self.step <= 0 or self.deadband < 0 or self.max_checks <= 0):
            raise ValueError("invalid follow identity, frame, stand-off, step or clearance parameters")

        self.track_age = round(seconds_parameter(self, "max_track_age_sec", 0.35) * SECOND_NS)
        self.input_age = round(seconds_parameter(self, "max_input_age_sec", 0.75) * SECOND_NS)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.map = self.odometry = self.health = self.track = None
        self.last_revision = self.last_track_stamp = 0
        self.last_goal = None
        self.last_diagnostic = None
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goals = self.create_publisher(ExplorationTarget, "follow/target", retained)
        self.diagnostics = self.create_publisher(DiagnosticArray, "follow/diagnostics", retained)
        self.create_subscription(OccupancyGrid3D, "mapping/occupancy", self.receive_map, retained, raw=True)
        self.create_subscription(Odometry, "localization/odometry", self.receive_odometry, qos_profile_sensor_data)
        self.create_subscription(InputStatus, "health/localization", self.receive_health, 5)
        self.create_subscription(TrackedTarget, "follow/track", self.receive_track,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.reset_epoch,
        )
        self.create_timer(0.05, self.update, clock=self.steady)

    def reset_epoch(self, _):
        self.map = self.odometry = self.health = self.track = None
        self.last_track_stamp = 0
        self.withdraw("clock reset cleared follow inputs")

    def receive_map(self, data):
        try:
            msg = occupancy_message(data)
            if msg.revision <= self.last_revision:
                return
            self.last_revision = msg.revision
            snapshot = OccupancySnapshot(msg)
        except ValueError:
            self.map = None
        else:
            self.map = ((snapshot, snapshot.stamp, self.steady.now().nanoseconds)
                        if snapshot.observed_count and snapshot.frame == self.frame else None)
        self.update()

    def receive_odometry(self, msg):
        self.odometry = msg, stamp_ns(msg.header.stamp), self.steady.now().nanoseconds

    def receive_health(self, msg):
        if msg.input_name == "localization":
            self.health = msg, stamp_ns(msg.header.stamp), self.steady.now().nanoseconds
            if msg.state != InputStatus.VALID:
                self.withdraw("localization health is invalid")

    def receive_track(self, msg):
        if msg.target_id != self.target_id:
            return
        stamp = stamp_ns(msg.header.stamp)
        now = self.get_clock().now().nanoseconds
        if not msg.valid or msg.header.frame_id != self.frame or not all(isfinite(value) for value in xyz(msg.position)):
            if self.last_track_stamp < stamp <= now and now - stamp <= self.track_age:
                self.last_track_stamp = stamp
            self.track = None
            self.withdraw("selected track observation is invalid")
            return
        if not (self.last_track_stamp < stamp <= now and now - stamp <= self.track_age):
            return
        self.last_track_stamp = stamp
        self.track = msg, stamp, self.steady.now().nanoseconds
        self.update()

    def report(self, level, detail):
        state = level, detail
        if state == self.last_diagnostic:
            return
        self.last_diagnostic = state
        self.diagnostics.publish(DiagnosticArray(
            header=Header(frame_id=self.frame, stamp=self.get_clock().now().to_msg()),
            status=[DiagnosticStatus(level=level, name=self.get_fully_qualified_name(), message=detail,
                                     values=[KeyValue(key="target_id", value=str(self.target_id))])],
        ))

    def withdraw(self, reason, *, level=DiagnosticStatus.WARN):
        if self.last_goal is not None:
            self.goals.publish(ExplorationTarget())
            self.last_goal = None
        self.report(level, reason)

    def update(self):
        now = self.get_clock().now().nanoseconds
        steady = self.steady.now().nanoseconds
        for item, age, name in ((self.map, self.input_age, "map"), (self.odometry, self.input_age, "odometry"),
                                (self.health, self.input_age, "localization report"),
                                (self.track, self.track_age, "selected track")):
            if item is None:
                self.withdraw(f"{name} is unavailable")
                return
            if not (0 < item[1] <= now and now - item[1] <= age and 0 <= steady - item[2] <= age):
                self.withdraw(f"{name} is stale or future-dated")
                return
        snapshot, odometry, health, track = self.map[0], self.odometry[0], self.health[0], self.track[0]
        last_valid = stamp_ns(health.last_valid_stamp)
        if (health.state != InputStatus.VALID or not 0 < last_valid <= now
                or now - last_valid > self.input_age or odometry.header.frame_id != self.frame
                or odometry.child_frame_id != self.base):
            self.withdraw("localization status or odometry frame is invalid")
            return
        start = xyz(odometry.pose.pose.position)
        target = xyz(track.position)
        if not all(isfinite(value) for value in (*start, target[0] - start[0], target[1] - start[1])):
            self.withdraw("relative target position is invalid")
            return
        goal = approach(start, target, self.standoff, self.step, self.deadband)
        if goal is None:
            self.withdraw("selected target is within stand-off", level=DiagnosticStatus.OK)
            return
        clearance = swept_clearance(snapshot, (start, goal[0]), self.padding, self.max_checks)
        if clearance.code != CheckClearance.Response.CLEAR:
            self.withdraw(clearance.detail)
            return
        position, yaw = goal
        key = snapshot.revision, self.track[1], position, yaw
        if key == self.last_goal:
            return
        self.goals.publish(ExplorationTarget(
            target_id=self.target_id, map_revision=snapshot.revision,
            goal=PoseStamped(header=Header(frame_id=self.frame, stamp=track.header.stamp), pose=Pose(
                position=Point(x=position[0], y=position[1], z=position[2]),
                orientation=Quaternion(z=sin(yaw / 2), w=cos(yaw / 2)),
            )),
        ))
        self.last_goal = key
        self.report(DiagnosticStatus.OK, "selected approach goal is ready")


def main(args=None):
    run_node(TargetFollower, args)
