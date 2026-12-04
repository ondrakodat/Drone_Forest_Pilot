"""Publish global routes and timed candidates from fresh goals, map and odometry."""

from copy import deepcopy
from dataclasses import dataclass, fields, replace
import json
from math import asin, dist, hypot, isfinite, sqrt
from time import time_ns

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from nav_msgs.msg import Odometry, Path
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Header, String

from forestpilot_health.relay import SECOND_NS, is_unit_quaternion, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import ExplorationTarget, InputStatus, NavigationPermission, NavigationStatus
from forestpilot_interfaces.msg import OccupancyGrid3D, TrajectoryCandidate, TrajectoryPoint, VehicleState
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import swept_clearance, vehicle_padding
from forestpilot_mapping.snapshot import OccupancySnapshot, occupancy_message
from forestpilot_planning.candidate import validate_candidate
from forestpilot_planning.global_path import plan_route
from forestpilot_planning.local_motion import MotionLimits, brake, local_trajectory, rotate, unit, validate_motion
from forestpilot_planning.local_motion import stationary_windows


def xyz(vector):
    return vector.x, vector.y, vector.z


def health_stamp(report):
    return max(stamp_ns(report.header.stamp), stamp_ns(report.last_valid_stamp))


def permission_snapshot(received):
    if received is None:
        return None
    lease, steady_at = received
    return {
        "trajectory_id": lease.trajectory_id, "map_revision": lease.map_revision,
        "granted": lease.granted, "detail": lease.detail, "frame": lease.header.frame_id,
        "issued_ros_ns": stamp_ns(lease.header.stamp), "expires_ros_ns": stamp_ns(lease.expires_at),
        "received_steady_ns": steady_at,
    }


def rotation(quaternion):
    return unit((*xyz(quaternion), quaternion.w))


def pose_message(position, orientation):
    return Pose(
        position=Point(x=position[0], y=position[1], z=position[2]),
        orientation=Quaternion(x=orientation[0], y=orientation[1], z=orientation[2], w=orientation[3]),
    )


def vector_message(vector):
    return Vector3(x=vector[0], y=vector[1], z=vector[2])


@dataclass(frozen=True)
class PublishedPlan:
    candidate: TrajectoryCandidate
    path: Path
    target_id: int
    detail: str
    expanded: int
    settled_at: int


def endpoint_matches_goal(position, endpoint, goal):
    remaining = tuple(end - start for start, end in zip(position, endpoint))
    if hypot(*remaining) <= 0.1:
        return True
    desired = tuple(end - start for start, end in zip(position, goal))
    length = hypot(*desired)
    if length <= 0.1:
        return False
    direction = tuple(axis / length for axis in desired)
    along = sum(axis * forward for axis, forward in zip(remaining, direction))
    lateral = hypot(*(axis - along * forward for axis, forward in zip(remaining, direction)))
    return 0 <= along <= length + 0.1 and lateral <= 0.1


class PathPlanner(Node):
    def __init__(self):
        super().__init__("path_planner")
        self.frame = self.declare_parameter("map_frame", "odom").value
        self.base = self.declare_parameter("base_frame", "base_link").value
        if self.frame == self.base or any(not f or f.startswith("/") for f in (self.frame, self.base)):
            raise ValueError("map and base frames must be distinct and nonempty without leading slashes")
        self.dimensions = self.declare_parameter("vehicle_dimensions_m", [0.66, 0.66, 0.72]).value
        self.margin = self.declare_parameter("safety_margin_m", 0.10).value
        self.uncertainty = self.declare_parameter("uncertainty_m", 0.05).value
        vehicle_padding(self.dimensions, self.margin, self.uncertainty)
        self.position_error = self.declare_parameter("max_position_stddev_m", 0.25).value
        self.attitude_error = self.declare_parameter("max_attitude_stddev_rad", 0.35).value
        if not all(isfinite(value) and value > 0 for value in (self.position_error, self.attitude_error)):
            raise ValueError("localization standard deviation limits must be finite and positive")
        self.max_expansions = self.declare_parameter("max_expansions", 8_000).value
        self.max_checks = self.declare_parameter("max_voxel_checks", 200_000).value
        if min(self.max_expansions, self.max_checks) <= 0:
            raise ValueError("planner search limits must be positive")
        defaults = MotionLimits()
        self.limits = MotionLimits(**{
            field.name: self.declare_parameter(field.name, getattr(defaults, field.name)).value
            for field in fields(defaults)
        })
        self.max_age = round(seconds_parameter(self, "max_age_sec", 0.75) * SECOND_NS)
        self.goal_max_age = round(seconds_parameter(self, "goal_max_age_sec", self.max_age / SECOND_NS) * SECOND_NS)
        self.allow_detour = self.declare_parameter("allow_detour", True).value
        self.allow_handoff = self.declare_parameter("allow_handoff", False).value
        self.allow_map_revalidation = self.declare_parameter("allow_map_revalidation", False).value
        trace = self.declare_parameter("trace_map_revalidation", False).value
        self.lease_rejections = (self.create_publisher(String, "planning/lease_rejections", 10)
                                 if trace and self.allow_handoff and self.allow_map_revalidation else None)
        self.withdrawals = self.create_publisher(String, "planning/withdrawals", 10) if trace else None
        if self.allow_handoff:
            self.priming_ns = round(seconds_parameter(self, "handoff_priming_sec", 2.2) * SECOND_NS)
            self.settle_ns = round(seconds_parameter(self, "handoff_settle_sec", 2.0) * SECOND_NS)
        else:
            self.priming_ns = self.settle_ns = 0
        self.refresh = round(seconds_parameter(self, "refresh_period_sec", 0.4) * SECOND_NS)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.map = self.odometry = self.health = self.goal = None
        self.pending_health = None
        self.last_revision = self.trajectory_id = self.last_plan_at = 0
        self.last_request = self.last_status = None
        self.last_dispatch = None
        self.current_plan = self.pending_plan = self.permission = self.vehicle = None
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.reset_epoch,
        )
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.paths = self.create_publisher(Path, "planning/global_path", qos)
        self.candidates = self.create_publisher(TrajectoryCandidate, "planning/candidate", qos)
        self.status = self.create_publisher(NavigationStatus, "planning/status", qos)
        self.diagnostics = self.create_publisher(DiagnosticArray, "planning/diagnostics", 5)
        self.create_subscription(OccupancyGrid3D, "mapping/occupancy", self.receive_map, qos, raw=True)
        self.create_subscription(ExplorationTarget, "exploration/target", self.receive_goal, qos)
        self.create_subscription(Odometry, "localization/odometry", self.receive_odometry, qos_profile_sensor_data)
        self.create_subscription(InputStatus, "health/localization", self.receive_health, 5)
        if self.allow_handoff:
            self.successors = self.create_publisher(TrajectoryCandidate, "planning/successor", 1)
            self.create_subscription(NavigationPermission, "safety/navigation_permission", self.receive_permission, 5)
            self.create_subscription(VehicleState, "vehicle/state", self.receive_vehicle, 5)
        self.update_timer = self.create_timer(seconds_parameter(self, "update_period_sec", 0.1),
                                              self.update, clock=self.steady)

    def reset_epoch(self, _):
        self.map = self.odometry = self.health = self.goal = None
        self.pending_health = None
        self.permission = self.vehicle = None
        self.last_request = None
        self.last_dispatch = None
        self.clear(NavigationStatus.INACTIVE, "ROS clock reset")

    def receive_map(self, data):
        revision = self.last_revision
        try:
            msg = occupancy_message(data)
            revision = msg.revision
            if revision <= self.last_revision:
                return
            snapshot = OccupancySnapshot(msg)
            if snapshot.frame != self.frame or (
                self.map is not None and snapshot.observed_count and snapshot.stamp < self.map[0].stamp
            ):
                raise ValueError("occupancy frame or acquisition stamp does not match the current map")
        except ValueError as error:
            self.map = None
            self.clear(NavigationStatus.REJECTED, str(error), revision)
            return
        self.last_revision = msg.revision
        self.map = (snapshot, self.steady.now().nanoseconds) if snapshot.observed_count else None
        self.dispatch_matching_inputs()

    def receive_odometry(self, msg):
        self.odometry = msg, self.steady.now().nanoseconds

    def receive_health(self, msg):
        if msg.input_name != "localization":
            return
        ros_now = self.get_clock().now().nanoseconds
        self.activate_health(ros_now)
        received = msg, self.steady.now().nanoseconds
        if (msg.state == InputStatus.VALID and stamp_ns(msg.header.stamp) > 0
                and stamp_ns(msg.last_valid_stamp) > 0 and health_stamp(msg) > ros_now):
            self.pending_health = received
        else:
            self.health = received
            self.pending_health = None

    def activate_health(self, ros_now):
        if self.pending_health is not None and health_stamp(self.pending_health[0]) <= ros_now:
            self.health, self.pending_health = self.pending_health, None

    def receive_permission(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if self.permission is None or stamp > stamp_ns(self.permission[0].header.stamp) or (
            stamp == stamp_ns(self.permission[0].header.stamp) and not msg.granted
        ):
            self.permission = msg, self.steady.now().nanoseconds

    def receive_vehicle(self, msg):
        self.vehicle = msg, self.steady.now().nanoseconds

    def receive_goal(self, msg):
        self.goal = (msg, self.steady.now().nanoseconds) if msg.target_id else None
        if self.goal is None:
            self.last_request = None
            self.clear(NavigationStatus.INACTIVE, "waiting for a navigation goal")
        else:
            self.dispatch_matching_inputs()

    def dispatch_matching_inputs(self):
        """Plan once when a new map and goal pair is ready, regardless of arrival order."""
        if self.map is None or self.goal is None:
            return
        snapshot, target = self.map[0], self.goal[0]
        revision = snapshot.revision
        if target.map_revision != revision:
            return
        now = self.steady.now().nanoseconds
        if self.last_dispatch is not None:
            last_revision, last_time = self.last_dispatch
            if revision == last_revision or now - last_time < self.update_timer.timer_period_ns:
                return
        self.last_dispatch = revision, now
        self.update()
        self.update_timer.reset()

    def require_fresh(self, ros_now, steady_now):
        self.activate_health(ros_now)
        for item, name in ((self.map, "map"), (self.odometry, "odometry"),
                           (self.health, "localization report"), (self.goal, "goal")):
            if item is None:
                raise ValueError(f"{name} is unavailable")
            value, receipt = item
            if name == "map":
                stamp = value.stamp
            elif name == "goal":
                stamp = stamp_ns(value.goal.header.stamp)
            else:
                stamp = stamp_ns(value.header.stamp)
            age = self.goal_max_age if name == "goal" else self.max_age
            if stamp > ros_now:
                raise ValueError(f"{name} is future-dated")
            if not (0 < stamp and ros_now - stamp <= age and steady_now - receipt <= age):
                raise ValueError(f"{name} is stale or missing its timestamp")
        health = self.health[0]
        last_valid = stamp_ns(health.last_valid_stamp)
        if health.state != InputStatus.VALID or not 0 < last_valid <= ros_now <= last_valid + self.max_age:
            raise ValueError("localization health is invalid or expired")

    def inputs(self, ros_now, steady_now):
        self.require_fresh(ros_now, steady_now)
        snapshot, odometry, target = self.map[0], self.odometry[0], self.goal[0]
        awaiting_pair = (self.allow_handoff and self.allow_map_revalidation and self.current_plan is not None
                         and self.current_plan.target_id == target.target_id)
        if target.map_revision != snapshot.revision and not awaiting_pair:
            raise ValueError("waiting for a navigation goal for the latest map revision")
        if target.goal.header.frame_id != self.frame or odometry.header.frame_id != self.frame or odometry.child_frame_id != self.base:
            raise ValueError("goal or odometry uses the wrong frame")
        initial, goal = odometry.pose.pose, target.goal.pose
        if not (is_unit_quaternion(initial.orientation) and is_unit_quaternion(goal.orientation)):
            raise ValueError("invalid localization or goal orientation")
        start, end = xyz(initial.position), xyz(goal.position)
        body_velocity = xyz(odometry.twist.twist.linear)
        covariance = odometry.pose.covariance[0::7]
        if (not all(isfinite(value) for value in (*start, *end, *body_velocity))
                or not all(isfinite(value) and value >= 0 for value in covariance)):
            raise ValueError("invalid localization, goal position or localization covariance")
        sigma = sqrt(max(covariance[:3]))
        if sigma > self.position_error or sqrt(max(covariance[3:])) > self.attitude_error:
            raise ValueError("localization uncertainty exceeds the planning limit")
        initial_rotation = rotation(initial.orientation)
        padding = vehicle_padding(self.dimensions, self.margin, max(self.uncertainty, 2 * sigma))
        return (snapshot, target.target_id, start, end, initial_rotation, rotation(goal.orientation),
                rotate(body_velocity, initial_rotation), padding)

    def report(self, header, state, detail, revision, candidate_id=0, target_id=0, expanded=0):
        key = state, detail, revision, candidate_id, target_id
        self.status.publish(NavigationStatus(
            header=header, state=state, detail=detail, map_revision=revision, trajectory_id=candidate_id,
        ))
        if self.last_status == key:
            return
        self.last_status = key
        severity = DiagnosticStatus.WARN if state == NavigationStatus.REJECTED else DiagnosticStatus.OK
        self.diagnostics.publish(DiagnosticArray(header=header, status=[DiagnosticStatus(
            name=self.get_fully_qualified_name(), level=severity, message=detail,
            values=[KeyValue(key=name, value=str(value)) for name, value in (
                ("target_id", target_id), ("trajectory_id", candidate_id),
                ("map_revision", revision), ("expanded_voxels", expanded),
            )],
        )]))

    def clear(self, state, detail, revision=0, target_id=0, expanded=0):
        plan, pending = self.current_plan, self.pending_plan
        self.current_plan = self.pending_plan = None
        header = Header(frame_id=self.frame, stamp=self.get_clock().now().to_msg())
        if self.last_status != (state, detail, revision, 0, target_id):
            self.paths.publish(Path(header=header))
            traced_at = (self.steady.now().nanoseconds
                         if self.withdrawals is not None and plan is not None else None)
            self.candidates.publish(TrajectoryCandidate(header=header, map_revision=revision))
            if traced_at is not None:
                self.trace_withdrawal(header, traced_at, plan, pending, state, detail, revision)
        self.report(header, state, detail, revision, target_id=target_id, expanded=expanded)

    def trace_withdrawal(self, header, steady_now, plan, pending, state, detail, revision):
        goal = self.goal[0] if self.goal is not None else None
        candidate = plan.candidate
        self.withdrawals.publish(String(data=json.dumps({
            "detail": detail, "state": state, "trajectory_id": candidate.trajectory_id,
            "candidate_revision": candidate.map_revision, "target_id": plan.target_id,
            "pending_trajectory_id": pending.candidate.trajectory_id if pending is not None else None,
            "map_revision": self.map[0].revision if self.map is not None else None,
            "withdrawal_revision": revision,
            "goal_revision": goal.map_revision if goal is not None else None,
            "goal_id": goal.target_id if goal is not None else None,
            "ros_now_ns": stamp_ns(header.stamp), "steady_now_ns": steady_now,
            "map_ros_ns": self.map[0].stamp if self.map is not None else None,
            "goal_ros_ns": stamp_ns(goal.goal.header.stamp) if goal is not None else None,
            "odometry_ros_ns": stamp_ns(self.odometry[0].header.stamp) if self.odometry is not None else None,
            "health_ros_ns": health_stamp(self.health[0]) if self.health is not None else None,
            "vehicle_ros_ns": stamp_ns(self.vehicle[0].header.stamp) if self.vehicle is not None else None,
            "permission": permission_snapshot(self.permission),
        })))

    def live_lease(self, candidate, now, steady_now):
        if self.permission is None:
            return False
        lease, received = self.permission
        return (lease.granted and lease.header.frame_id == self.frame and 0 < stamp_ns(lease.header.stamp) <= now
                and lease.trajectory_id == candidate.trajectory_id and lease.map_revision == candidate.map_revision
                and now < stamp_ns(lease.expires_at) <= stamp_ns(candidate.expires_at)
                and 0 <= steady_now - received < 250_000_000)

    def reject_missing_lease(self, candidate, revision, now, steady_now):
        if self.lease_rejections is not None:
            self.lease_rejections.publish(String(data=json.dumps({
                "trajectory_id": candidate.trajectory_id, "candidate_revision": candidate.map_revision,
                "candidate_expires_ros_ns": stamp_ns(candidate.expires_at), "map_revision": revision,
                "goal_revision": self.goal[0].map_revision, "frame": self.frame,
                "ros_now_ns": now, "steady_now_ns": steady_now, "permission": permission_snapshot(self.permission),
            })))
        raise ValueError("current trajectory has no live lease during map revalidation")

    def in_vehicle_mode(self, now, steady_now, *modes):
        if self.vehicle is None:
            return False
        vehicle, received = self.vehicle
        age = now - stamp_ns(vehicle.header.stamp)
        return (vehicle.connected and vehicle.armed and not vehicle.failsafe and vehicle.mode in modes
                and 0 <= age < self.max_age and 0 <= steady_now - received < self.max_age)

    def handoff_start(self, snapshot, target_id, position, goal, orientation, velocity, now, steady_now):
        if self.pending_plan is not None:
            pending = self.pending_plan.candidate
            if self.allow_map_revalidation and pending.map_revision != snapshot.revision:
                self.pending_plan = None
                self.successors.publish(TrajectoryCandidate())
            elif self.live_lease(pending, now.nanoseconds, steady_now):
                self.current_plan, self.pending_plan = self.pending_plan, None
                self.paths.publish(self.current_plan.path)
        plan = self.current_plan
        candidate = plan.candidate
        final = candidate.points[-1].pose
        endpoint = xyz(final.position)
        finish = stamp_ns(candidate.header.stamp) + stamp_ns(candidate.points[-1].time_from_start)
        if (plan.target_id != target_id or now.nanoseconds >= finish
                or not endpoint_matches_goal(position, endpoint, goal)):
            raise ValueError("current trajectory no longer fits the goal, map or execution window")

        header = Header(frame_id=self.frame, stamp=now.to_msg())
        if candidate.map_revision != snapshot.revision:
            if not self.allow_map_revalidation or not self.in_vehicle_mode(
                now.nanoseconds, steady_now, VehicleState.MODE_HOLD, VehicleState.MODE_OFFBOARD,
            ):
                raise ValueError("current trajectory no longer fits the map revision")
            if not self.live_lease(candidate, now.nanoseconds, steady_now):
                # The planner can skip a revision or see the map after its lease.
                granted_revision = self.permission[0].map_revision if self.permission is not None else 0
                if granted_revision <= candidate.map_revision:
                    self.reject_missing_lease(candidate, snapshot.revision, now.nanoseconds, steady_now)
                rebound = deepcopy(candidate)
                rebound.map_revision = granted_revision
                if not self.live_lease(rebound, now.nanoseconds, steady_now):
                    self.reject_missing_lease(candidate, snapshot.revision, now.nanoseconds, steady_now)
                candidate = rebound
                self.current_plan = plan = replace(plan, candidate=candidate)

        self.report(header, NavigationStatus.CANDIDATE_READY, plan.detail, candidate.map_revision,
                    candidate.trajectory_id, target_id, plan.expanded)
        if (self.pending_plan is not None or not plan.settled_at <= now.nanoseconds < finish - 300_000_000
                or candidate.map_revision != snapshot.revision or self.goal[0].map_revision != snapshot.revision
                or not self.in_vehicle_mode(now.nanoseconds, steady_now, VehicleState.MODE_OFFBOARD)
                or dist(endpoint, goal) <= 0.1
                or not self.live_lease(candidate, now.nanoseconds, steady_now)):
            return None
        heading = rotation(final.orientation)
        chord = min(dist(orientation, heading), dist(orientation, tuple(-value for value in heading)))
        if dist(position, endpoint) <= 0.08 and hypot(*velocity) <= 0.12 and 4 * asin(min(1.0, chord / 2)) <= 0.1:
            return endpoint, heading, (0.0, 0.0, 0.0)
        return None

    def update(self):
        if self.goal is None:
            self.clear(NavigationStatus.INACTIVE, "waiting for a navigation goal")
            return
        steady_now = self.steady.now().nanoseconds
        revision = self.map[0].revision if self.map is not None else 0
        target_id = self.goal[0].target_id
        now = self.get_clock().now()
        try:
            snapshot, target_id, start, goal, initial, final, velocity, padding = self.inputs(
                now.nanoseconds, steady_now,
            )
            successor = self.allow_handoff and self.current_plan is not None
            if successor:
                seam = self.handoff_start(snapshot, target_id, start, goal, initial, velocity, now, steady_now)
                if seam is None:
                    return
                start, initial, velocity = seam
            elif self.allow_handoff and self.in_vehicle_mode(now.nanoseconds, steady_now, VehicleState.MODE_OFFBOARD):
                raise ValueError("a new initial trajectory requires exiting Offboard")
        except ValueError as error:
            self.last_request = None
            self.clear(NavigationStatus.REJECTED, str(error), revision, target_id)
            return
        request = revision, target_id, start, goal, initial, final, velocity, padding, successor
        if request == self.last_request and steady_now - self.last_plan_at < self.refresh:
            return
        self.last_request, self.last_plan_at = request, steady_now
        expanded = 0
        try:
            braking = brake(start, initial, velocity, self.limits)
            stop = braking[-1].position
            braking_sweep = swept_clearance(snapshot, (start, stop), padding, self.max_checks)
            if braking_sweep.code != CheckClearance.Response.CLEAR:
                raise ValueError(f"stopping segment rejected: {braking_sweep.detail}")
            route = plan_route(snapshot, stop, goal, padding, self.max_expansions, self.max_checks,
                               allow_detour=self.allow_detour)
            expanded = route.expanded
            if not route.points:
                raise ValueError(route.detail)
            samples = local_trajectory(snapshot, route.points, braking, final, padding, self.limits, self.max_checks)
            sweep = swept_clearance(snapshot, (sample.position for sample in samples), padding, self.max_checks)
            if sweep.code != CheckClearance.Response.CLEAR:
                raise ValueError(f"timed candidate rejected: {sweep.detail}")
            now = self.get_clock().now()
            self.require_fresh(now.nanoseconds, self.steady.now().nanoseconds)
            self.publish_plan(now, snapshot, target_id, route, samples, initial, final, start, successor=successor)
        except ValueError as error:
            self.clear(NavigationStatus.REJECTED, str(error), revision, target_id, expanded)

    def publish_plan(self, now, snapshot, target_id, route, samples, initial, final, start, *, successor):
        header = Header(frame_id=self.frame, stamp=now.to_msg())
        if self.allow_handoff:
            samples, settled_offset = stationary_windows(samples, 0 if successor else self.priming_ns,
                                                         self.settle_ns, self.limits.max_path_points)
        self.trajectory_id = max(time_ns(), self.trajectory_id + 1)
        expiry = now + Duration(nanoseconds=samples[-1].elapsed_ns + self.refresh)
        candidate = TrajectoryCandidate(
            header=header, trajectory_id=self.trajectory_id, map_revision=snapshot.revision,
            expires_at=expiry.to_msg(),
            points=[TrajectoryPoint(
                pose=pose_message(sample.position, sample.orientation),
                linear_velocity=vector_message(sample.velocity),
                linear_acceleration=vector_message(sample.acceleration),
                time_from_start=Duration(nanoseconds=sample.elapsed_ns).to_msg(),
            ) for sample in samples],
        )
        error = validate_candidate(candidate, self.frame, snapshot.revision, now.nanoseconds)
        error = error or validate_motion(candidate.points, self.limits)
        if error:
            raise ValueError(error)
        waypoints = route.points if start == route.points[0] else (start, *route.points)
        path = [PoseStamped(header=header, pose=pose_message(p, initial)) for p in waypoints[:-1]]
        path.append(PoseStamped(header=header, pose=pose_message(waypoints[-1], final)))
        path_message = Path(header=header, poses=path)
        if self.allow_handoff:
            plan = PublishedPlan(candidate, path_message, target_id, route.detail, route.expanded,
                                 now.nanoseconds + settled_offset)
            if successor:
                self.pending_plan = plan
                self.successors.publish(candidate)
                return
            self.current_plan = plan
        self.paths.publish(path_message)
        self.candidates.publish(candidate)
        self.report(header, NavigationStatus.CANDIDATE_READY, route.detail, snapshot.revision,
                    candidate.trajectory_id, target_id, route.expanded)


def main(args=None):
    run_node(PathPlanner, args)
