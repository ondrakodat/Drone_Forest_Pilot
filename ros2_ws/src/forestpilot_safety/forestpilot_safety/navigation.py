"""Verify navigation prerequisites, issue leases and request safe vehicle modes."""

from copy import deepcopy
from dataclasses import dataclass, fields
from math import atan2, dist, hypot, isfinite, remainder, sqrt, tau
from time import monotonic_ns, time_ns

from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

from forestpilot_health.relay import SECOND_NS, is_unit_quaternion, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import NavigationPermission, NavigationStatus, OccupancyGrid3D
from forestpilot_interfaces.msg import SafeResponseRequest, SafetyStatus, TrajectoryCandidate, VehicleState
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import swept_clearance, vehicle_padding
from forestpilot_mapping.snapshot import OccupancySnapshot, occupancy_message
from forestpilot_planning.candidate import validate_candidate
from forestpilot_planning.local_motion import MotionLimits, brake, rotate, unit, validate_motion
from forestpilot_safety.machine import SafetyMachine
from forestpilot_safety.permission import permission_denial
from forestpilot_safety.revalidation_timing import RevalidationTiming

RESPONSE = {"hold": SafeResponseRequest.HOLD, "land": SafeResponseRequest.LAND}
AUTONOMY_MODES = (VehicleState.MODE_HOLD, VehicleState.MODE_OFFBOARD)
EXIT_MODES = (VehicleState.MODE_HOLD, VehicleState.MODE_LAND, VehicleState.MODE_RETURN, VehicleState.MODE_MANUAL)
CLEAR = CheckClearance.Response.CLEAR


@dataclass(frozen=True)
class Received:
    value: object
    steady: int


@dataclass
class ClearanceWindow:
    proof: Received | None = None
    in_flight: Received | None = None

    def reset(self, client):
        if self.in_flight is not None:
            client.remove_pending_request(self.in_flight.value)
            self.in_flight.value.cancel()
        self.proof = self.in_flight = None


def xyz(vector):
    return vector.x, vector.y, vector.z


def yaw(quaternion):
    x, y, z, w = (*xyz(quaternion), quaternion.w)
    norm = x * x + y * y + z * z + w * w
    return atan2(2 * (w * z + x * y), norm - 2 * (y * y + z * z))


def setpoint_at(candidate, now):
    elapsed = now - stamp_ns(candidate.header.stamp)
    for first, last in zip(candidate.points, candidate.points[1:]):
        low, high = stamp_ns(first.time_from_start), stamp_ns(last.time_from_start)
        if low <= elapsed < high:
            fraction = (elapsed - low) / (high - low)
            start = xyz(first.pose.position)
            delta = tuple(b - a for a, b in zip(start, xyz(last.pose.position)))
            position = tuple(a + fraction * d for a, d in zip(start, delta))
            velocity = tuple(d * SECOND_NS / (high - low) for d in delta)
            heading = yaw(first.pose.orientation)
            return position, velocity, heading + fraction * remainder(yaw(last.pose.orientation) - heading, tau)
    return None


class NavigationGuard:
    def __init__(self, node):
        self.node = node
        self.frame = node.declare_parameter("map_frame", "odom").value
        self.base = node.declare_parameter("base_frame", "base_link").value
        if self.frame == self.base or any(not value or value.startswith("/") for value in (self.frame, self.base)):
            raise ValueError("map and base frames must be distinct and nonempty")
        self.dimensions = node.declare_parameter("vehicle_dimensions_m", [0.66, 0.66, 0.72]).value
        self.margin = node.declare_parameter("safety_margin_m", 0.10).value
        self.uncertainty = node.declare_parameter("uncertainty_m", 0.05).value
        vehicle_padding(self.dimensions, self.margin, self.uncertainty)
        self.position_error = self.positive("max_position_stddev_m", 0.25)
        self.attitude_error = self.positive("max_attitude_stddev_rad", 0.35)
        self.start_error = self.positive("max_start_error_m", 0.4)
        self.velocity_error = self.positive("max_start_velocity_error_mps", 0.5)
        defaults = MotionLimits()
        self.limits = MotionLimits(**{
            field.name: node.declare_parameter(field.name, getattr(defaults, field.name)).value
            for field in fields(defaults)
        })
        self.max_checks = node.declare_parameter("max_voxel_checks", 200_000).value
        if self.max_checks <= 0:
            raise ValueError("max_voxel_checks must be positive")
        self.map_age = self.duration("max_map_age_sec", 1.0)
        self.odom_age = self.duration("max_odometry_age_sec", 0.5)
        self.status_age = self.duration("max_status_age_sec", 0.6)
        self.candidate_age = self.duration("max_candidate_age_sec", 0.65)
        self.proof_age = self.duration("max_clearance_age_sec", 0.35)
        self.lease = self.duration("permission_lease_sec", 0.2)
        self.response_age = self.duration("response_timeout_sec", 1.5)
        self.machine = SafetyMachine(self.duration("recovery_dwell_sec", 0.3), self.response_age)
        if self.lease > self.proof_age or self.response_age <= self.lease:
            raise ValueError("permission lease must fit within clearance freshness and response timeout")
        normal = node.declare_parameter("stop_response", "hold").value
        critical = node.declare_parameter("emergency_response", "land").value
        if normal not in RESPONSE or critical not in RESPONSE:
            raise ValueError("safe responses must be hold or land")
        self.normal_response, self.emergency_response = RESPONSE[normal], RESPONSE[critical]
        self.battery_age = self.duration("max_battery_age_sec", 3.0)
        self.low = self.positive("low_battery_fraction", 0.15)
        self.critical = self.positive("critical_battery_fraction", 0.08)
        if not self.critical < self.low <= 1:
            raise ValueError("battery thresholds require 0 < critical < low <= 1")
        self.require_battery = node.declare_parameter("require_battery", False).value
        self.allow_handoff = node.declare_parameter("allow_handoff", False).value
        self.allow_map_revalidation = node.declare_parameter("allow_map_revalidation", False).value
        trace = node.declare_parameter("trace_map_revalidation", False).value
        self.timing = RevalidationTiming(node) if trace and self.allow_map_revalidation else None
        self.battery_seen = False
        self.last_armed = False
        self.latest_revision = self.latest_candidate = 0
        self.map = self.candidate = None
        self.map_error = "map is unavailable"
        self.trajectory_error = "candidate is unavailable"
        self.samples = {}
        self.clearance_window = ClearanceWindow()
        self.successor_window = ClearanceWindow()
        self.map_window = ClearanceWindow()
        self.bound_candidate = self.map_candidate = self.last_grant = None
        self.successor = self.handoff_planner = self.active_planner = None
        self.request = None
        self.request_counter = 0
        self.permission = node.create_publisher(NavigationPermission, "safety/navigation_permission", 5)
        self.responses = node.create_publisher(SafeResponseRequest, "safety/safe_response", 5)
        self.clearance = node.create_client(CheckClearance, "safety/check_clearance")
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid3D, "mapping/occupancy", self.receive_map, retained, raw=True)
        node.create_subscription(TrajectoryCandidate, "planning/candidate", self.receive_candidate, retained)
        if self.allow_handoff:
            node.create_subscription(TrajectoryCandidate, "planning/successor", self.receive_successor, 1)
        node.create_subscription(NavigationStatus, "planning/status", self.receiver("planner"), retained)
        node.create_subscription(VehicleState, "vehicle/state", self.receiver("vehicle"), 5)
        node.create_subscription(Odometry, "localization/odometry", self.receiver("odometry"), qos_profile_sensor_data)
        node.create_subscription(BatteryState, "vehicle/battery", self.receive_battery, qos_profile_sensor_data)
        node.create_service(Trigger, "safety/reset_emergency", self.reset_emergency)

    def positive(self, name, default):
        value = self.node.declare_parameter(name, default).value
        if not isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
        return value

    def duration(self, name, default):
        return max(1, round(seconds_parameter(self.node, name, default) * SECOND_NS))

    def received(self, value):
        return Received(value, self.node.steady.now().nanoseconds)

    def receiver(self, name):
        def receive(msg):
            self.samples[name] = self.received(msg)

        return receive

    def receive_battery(self, message):
        if message.present and isfinite(message.percentage) and 0 <= message.percentage <= 1:
            self.battery_seen = True
        self.samples["battery"] = self.received(message)

    def receive_map(self, data):
        received_at = monotonic_ns() if self.timing is not None and self.last_grant is not None else None
        try:
            msg = occupancy_message(data)
            if msg.revision <= self.latest_revision:
                return
            self.latest_revision = msg.revision
            snapshot = OccupancySnapshot(msg)
            if snapshot.frame != self.frame or not snapshot.observed_count:
                raise ValueError("map is empty or in the wrong frame")
            if self.map is not None and snapshot.stamp < self.map.value.stamp:
                raise ValueError("map acquisition stamp regressed")
        except ValueError as error:
            self.map = None
            self.map_error = str(error)
        else:
            self.map = self.received(snapshot)
            if received_at is not None:
                self.timing.begin(snapshot.revision, self.last_grant, received_at)
        if self.allow_map_revalidation and self.last_grant is not None:
            self.node.check()

    def receive_candidate(self, msg):
        identity = msg.trajectory_id
        if identity and self.candidate is not None and identity == self.candidate.value.trajectory_id:
            if self.candidate.value != msg:
                self.candidate = None
                self.trajectory_error = "content changed under the same trajectory identity"
                self.clearance_window.reset(self.clearance)
                self.clear_successor()
                self.reset_map_authority()
            return
        if identity and identity <= self.latest_candidate:
            return
        if identity:
            self.latest_candidate = identity
            self.candidate = self.received(msg)
        else:
            self.candidate = None
            self.trajectory_error = "candidate was withdrawn"
        self.clearance_window.reset(self.clearance)
        self.handoff_planner = None
        self.clear_successor()
        self.reset_map_authority()

    def reset_map_authority(self):
        self.map_window.reset(self.clearance)
        self.bound_candidate = self.map_candidate = self.last_grant = None

    def clear_successor(self):
        self.successor = None
        self.successor_window.reset(self.clearance)

    def receive_successor(self, msg):
        if msg.trajectory_id == 0:
            self.clear_successor()
        elif self.candidate is not None and msg.trajectory_id > self.latest_candidate:
            self.latest_candidate = msg.trajectory_id
            self.clear_successor()
            if msg.map_revision == (self.bound_candidate or self.candidate.value).map_revision:
                self.successor = self.received(msg)
        elif self.successor is not None and self.successor.value.trajectory_id == msg.trajectory_id:
            if self.successor.value != msg:
                self.clear_successor()

    def reset_epoch(self):
        self.samples.clear()
        self.map = self.candidate = None
        self.map_error = "map is unavailable after a clock reset"
        self.trajectory_error = "candidate is unavailable after a clock reset"
        self.clearance_window.reset(self.clearance)
        self.clear_successor()
        self.handoff_planner = self.active_planner = None
        self.reset_map_authority()
        self.request = None

    @staticmethod
    def fresh(sample, stamp, now, steady_now, age):
        return sample is not None and 0 < stamp <= now and now - stamp <= age and steady_now - sample.steady <= age

    def sample(self, name, now, steady_now, age):
        sample = self.samples.get(name)
        if sample is not None and self.fresh(sample, stamp_ns(sample.value.header.stamp), now, steady_now, age):
            return sample.value
        return None

    def vehicle_condition(self, now, steady_now):
        vehicle = self.sample("vehicle", now, steady_now, self.status_age)
        connected = vehicle is not None and vehicle.connected
        if connected:
            self.last_armed = vehicle.armed
        emergency = ""
        if not connected and self.last_armed:
            emergency = "vehicle link lost while last known armed"
        elif connected and vehicle.armed and vehicle.failsafe:
            emergency = "flight controller reported failsafe while armed"
        stopped = connected and (not vehicle.armed or vehicle.mode in EXIT_MODES)
        active = connected and vehicle.armed and vehicle.mode == VehicleState.MODE_OFFBOARD
        return vehicle if connected else None, active, stopped, emergency

    def battery_fault(self, now, steady_now):
        battery = self.sample("battery", now, steady_now, self.battery_age)
        if battery is None or not battery.present or not isfinite(battery.percentage) or not 0 <= battery.percentage <= 1:
            return ("battery telemetry missing, invalid or expired" if self.require_battery or self.battery_seen else ""), False
        if battery.percentage <= self.critical:
            return "battery is critical", True
        return ("battery is low" if battery.percentage <= self.low else ""), False

    def stopping_state(self, odometry):
        if odometry is None:
            raise ValueError("normalized odometry is missing or expired")
        if (odometry.header.frame_id != self.frame or odometry.child_frame_id != self.base
                or not is_unit_quaternion(odometry.pose.pose.orientation)):
            raise ValueError("normalized odometry uses invalid frames or orientation")
        pose = odometry.pose.pose
        position, velocity = xyz(pose.position), xyz(odometry.twist.twist.linear)
        covariance = odometry.pose.covariance[0::7]
        if (not all(isfinite(value) for value in (*position, *velocity))
                or not all(isfinite(value) and value >= 0 for value in covariance)):
            raise ValueError("normalized odometry has invalid motion or covariance")
        sigma = sqrt(max(covariance[:3]))
        if sigma > self.position_error or sqrt(max(covariance[3:])) > self.attitude_error:
            raise ValueError("localization uncertainty exceeds the safety limit")
        orientation = unit((*xyz(pose.orientation), pose.orientation.w))
        velocity = rotate(velocity, orientation)
        padding = vehicle_padding(self.dimensions, self.margin, max(self.uncertainty, 2 * sigma))
        return position, orientation, velocity, padding

    def verify_trajectory(self, candidate, snapshot, planner, odometry, now, *, executing=False):
        if len(candidate.points) > self.limits.max_path_points:
            return "candidate exceeds the permitted sample count"
        reason = validate_candidate(candidate, self.frame, snapshot.revision, now)
        if reason:
            return reason
        start_stamp = stamp_ns(candidate.header.stamp)
        if not 0 <= now - start_stamp < self.candidate_age:
            return "candidate start is stale or future-dated"
        if start_stamp + stamp_ns(candidate.points[-1].time_from_start) <= now:
            return "candidate execution window has ended"
        if planner.trajectory_id != candidate.trajectory_id or planner.map_revision != candidate.map_revision:
            return "planner status identifies a different candidate or map"
        reason = validate_motion(candidate.points, self.limits)
        if reason:
            return reason
        start, orientation, velocity, padding = odometry
        if executing:
            reference = setpoint_at(candidate, now)
            if (reference is None or dist(start, reference[0]) > self.start_error
                    or dist(velocity, reference[1]) > self.velocity_error):
                return "executing trajectory does not match the current localization and velocity"
        else:
            first = candidate.points[0]
            if (dist(start, xyz(first.pose.position)) > self.start_error
                    or dist(velocity, xyz(first.linear_velocity)) > self.velocity_error):
                return "candidate start does not match the current localization and velocity"
        try:
            stop = brake(start, orientation, velocity, self.limits)[-1].position
        except ValueError as error:
            return str(error)
        stopping = swept_clearance(snapshot, (start, stop), padding, self.max_checks)
        if stopping.code != CLEAR:
            return f"stopping envelope rejected: {stopping.detail}"
        if executing:
            tracking = swept_clearance(snapshot, (start, reference[0]), padding, self.max_checks)
            if tracking.code != CLEAR:
                return f"tracking envelope rejected: {tracking.detail}"
        positions = [xyz(point.pose.position) for point in candidate.points]
        length = sum(dist(a, b) for a, b in zip(positions, positions[1:]))
        if not isfinite(length) or length > self.limits.horizon_m + 1e-8:
            return "candidate exceeds the local planning region"
        sweep = swept_clearance(snapshot, positions, padding, self.max_checks)
        if sweep.code != CLEAR:
            return f"candidate envelope rejected: {sweep.detail}"
        return ""

    def independent_proof(self, candidate, now, steady_now, window):
        if window.in_flight is not None:
            future = window.in_flight.value
            if steady_now - window.in_flight.steady >= self.proof_age:
                window.reset(self.clearance)
            elif future.done():
                if self.timing is not None and window is self.map_window:
                    self.timing.reply()
                window.proof = (Received(future.result(), steady_now)
                                if not future.cancelled() and future.exception() is None else None)
                window.in_flight = None
        proof = window.proof
        if (proof is not None and (proof.value is None or not self.fresh(
            proof, stamp_ns(proof.value.checked_at), now, steady_now, self.proof_age,
        ))):
            window.proof = proof = None
        if (window is self.map_window and proof is not None
                and proof.value.result == CheckClearance.Response.MAP_UNAVAILABLE
                and proof.value.trajectory_id == candidate.trajectory_id
                and 0 < proof.value.map_revision < candidate.map_revision):
            # The service can receive the request before its copy of the map.
            # Retry on the next check, within the already issued lease.
            window.proof = None
            return None, "waiting for independent clearance"
        refresh_due = proof is None or max(
            now - stamp_ns(proof.value.checked_at), steady_now - proof.steady,
        ) >= self.proof_age - self.lease
        if refresh_due and window.in_flight is None and self.clearance.service_is_ready():
            if self.timing is not None and window is self.map_window:
                self.timing.request(monotonic_ns())
            future = self.clearance.call_async(CheckClearance.Request(candidate=candidate))
            window.in_flight = Received(future, steady_now)
            if window is self.map_window:
                future.add_done_callback(lambda completed: self.map_clearance_ready(window, completed))
        if proof is not None and proof.value.result != CLEAR:
            return None, proof.value.detail or "independent clearance rejected the candidate"
        if proof is not None and (proof.value.trajectory_id != candidate.trajectory_id
                                  or proof.value.map_revision != candidate.map_revision):
            return None, "independent clearance belongs to a different candidate or map"
        return (proof.value, "") if proof is not None else (None, "waiting for independent clearance")

    def map_clearance_ready(self, window, completed):
        if (window is self.map_window and window.in_flight is not None
                and window.in_flight.value is completed and not completed.cancelled()
                and completed.exception() is None):
            if self.timing is not None:
                self.timing.reply()
            self.node.check()

    def try_successor(self, candidate, snapshot, odometry, now, steady_now):
        staged = self.successor
        if staged is None:
            return None
        next_candidate = staged.value
        if not self.fresh(staged, stamp_ns(next_candidate.header.stamp), now, steady_now, self.candidate_age):
            self.clear_successor()
            return None
        planner = NavigationStatus(header=next_candidate.header, state=NavigationStatus.CANDIDATE_READY,
                                   map_revision=next_candidate.map_revision, trajectory_id=next_candidate.trajectory_id)
        if self.verify_trajectory(next_candidate, snapshot, planner, odometry, now):
            self.clear_successor()
            return None
        outgoing, incoming = setpoint_at(candidate, now), setpoint_at(next_candidate, now)
        if (outgoing is None or incoming is None or dist(outgoing[0], incoming[0]) > 0.1
                or dist(outgoing[1], incoming[1]) > 0.2 or abs(remainder(outgoing[2] - incoming[2], tau)) > 0.1
                or swept_clearance(snapshot, (outgoing[0], incoming[0]), odometry[3], self.max_checks).code != CLEAR):
            self.clear_successor()
            return None
        proof, _ = self.independent_proof(next_candidate, now, steady_now, self.successor_window)
        if proof is None:
            return None

        self.clearance_window.reset(self.clearance)
        self.candidate, self.successor = staged, None
        self.reset_map_authority()
        self.clearance_window, self.successor_window = self.successor_window, ClearanceWindow()
        self.active_planner = self.received(planner)
        self.handoff_planner = candidate.trajectory_id, self.active_planner
        return next_candidate, proof

    def current_grant(self, candidate, now, steady_now):
        if self.last_grant is None:
            return False
        lease = self.last_grant.value
        issued, expires = stamp_ns(lease.header.stamp), stamp_ns(lease.expires_at)
        return (lease.trajectory_id == candidate.trajectory_id and lease.map_revision == candidate.map_revision
                and issued <= now < expires and 0 <= steady_now - self.last_grant.steady < expires - issued)

    def newer_grant_stamp(self, now):
        return self.last_grant is None or now > stamp_ns(self.last_grant.value.header.stamp)

    def revalidate_map(self, candidate, snapshot, planner, odometry, now, steady_now, *, executing=False):
        if not self.current_grant(candidate, now, steady_now):
            return candidate, None, "map revalidation exceeded the previous lease"
        if self.map_candidate is None or self.map_candidate.map_revision != snapshot.revision:
            self.clear_successor()
            self.map_window.reset(self.clearance)
            self.map_candidate = deepcopy(candidate)
            self.map_candidate.map_revision = snapshot.revision
        revised = self.map_candidate
        planner = deepcopy(planner)
        planner.map_revision = snapshot.revision
        started = monotonic_ns() if self.timing is not None else None
        reason = self.verify_trajectory(revised, snapshot, planner, odometry, now, executing=executing)
        if started is not None:
            self.timing.local_check(started)
        if reason:
            return candidate, None, reason
        proof, detail = self.independent_proof(revised, now, steady_now, self.map_window)
        if proof is None:
            return candidate, None, "" if detail == "waiting for independent clearance" else detail
        if not self.newer_grant_stamp(now):
            return candidate, None, ""

        self.clearance_window.reset(self.clearance)
        self.clearance_window, self.map_window = self.map_window, ClearanceWindow()
        self.bound_candidate, self.map_candidate = revised, None
        return revised, proof, ""

    def check(self, now, steady_now, input_faults):
        faults = dict(input_faults)
        if self.map is None:
            faults["map"] = self.map_error
        elif not self.fresh(self.map, self.map.value.stamp, now, steady_now, self.map_age):
            faults["map"] = "map is stale or future-dated"
        planner = self.sample("planner", now, steady_now, self.status_age)
        self.active_planner = self.samples.get("planner")
        if planner is None:
            faults["planner"] = "planner report missing or expired"
        elif planner.state not in (NavigationStatus.CANDIDATE_READY, NavigationStatus.EXECUTING):
            faults["planner"] = f"planner has no ready candidate ({planner.detail})"
        elif (self.handoff_planner is not None and self.candidate is not None
              and planner.trajectory_id == self.handoff_planner[0]
              and self.fresh(self.handoff_planner[1], stamp_ns(self.handoff_planner[1].value.header.stamp),
                             now, steady_now, self.status_age)):
            self.active_planner = self.handoff_planner[1]
            planner = self.active_planner.value
        else:
            self.handoff_planner = None
        vehicle, active, stopped, emergency = self.vehicle_condition(now, steady_now)
        if vehicle is None:
            faults["communication"] = "vehicle link missing, expired or disconnected"
        elif vehicle.failsafe or vehicle.mode == VehicleState.MODE_UNKNOWN:
            faults["vehicle"] = "flight controller in failsafe or mode unavailable"
        elif not vehicle.armed or vehicle.mode not in AUTONOMY_MODES:
            faults["vehicle"] = "vehicle must be armed in Hold or Offboard"
        battery_fault, critical = self.battery_fault(now, steady_now)
        if battery_fault:
            faults["battery"] = battery_fault
        if critical and self.last_armed:
            emergency = emergency or "critical battery while last known armed"
        odometry = None
        try:
            odometry = self.stopping_state(self.sample("odometry", now, steady_now, self.odom_age))
        except ValueError as error:
            faults["odometry"] = str(error)
        candidate = None
        proof = None
        if self.candidate is None:
            faults["trajectory"] = self.trajectory_error
        elif not self.fresh(
            self.candidate, stamp_ns(self.candidate.value.header.stamp), now, steady_now, self.candidate_age,
        ) or stamp_ns(self.candidate.value.expires_at) <= now:
            faults["trajectory"] = "candidate is stale, future-dated or expired"
        else:
            candidate = self.bound_candidate or self.candidate.value
            if "map" not in faults and "planner" not in faults and odometry is not None:
                snapshot = self.map.value
                executing = (vehicle is not None and vehicle.mode == VehicleState.MODE_OFFBOARD
                             and self.current_grant(candidate, now, steady_now))
                if (self.allow_map_revalidation and not faults and not emergency and vehicle.mode in AUTONOMY_MODES
                        and self.machine.state == SafetyStatus.NORMAL
                        and candidate.map_revision < snapshot.revision and planner.trajectory_id == candidate.trajectory_id
                        and self.candidate.value.map_revision <= planner.map_revision <= candidate.map_revision):
                    candidate, proof, reason = self.revalidate_map(
                        candidate, snapshot, planner, odometry, now, steady_now, executing=executing,
                    )
                else:
                    if (self.bound_candidate is not None and planner.trajectory_id == candidate.trajectory_id
                            and self.candidate.value.map_revision <= planner.map_revision < candidate.map_revision):
                        planner = deepcopy(planner)
                        planner.map_revision = candidate.map_revision
                    reason = self.verify_trajectory(candidate, snapshot, planner, odometry, now, executing=executing)
                if reason:
                    faults["trajectory"] = reason
        if not faults and self.map_candidate is None:
            proof, detail = self.independent_proof(candidate, now, steady_now, self.clearance_window)
            if detail:
                faults["clearance"] = detail
            elif active and self.machine.state == SafetyStatus.NORMAL:
                handoff = self.try_successor(candidate, self.map.value, odometry, now, steady_now)
                if handoff is not None:
                    candidate, proof = handoff
        elif faults:
            self.clearance_window.reset(self.clearance)
            self.clear_successor()
            self.reset_map_authority()

        state = self.machine.step(steady_now, faulty=bool(faults), emergency=emergency, active=active, stopped=stopped)
        if state == SafetyStatus.EMERGENCY:
            faults["emergency"] = self.machine.emergency_reason
        return state, faults, candidate, proof, vehicle, active

    def source_deadline(self, now, steady_now):
        samples = (
            (self.map, self.map.value.stamp, self.map_age),
            (self.candidate, stamp_ns(self.candidate.value.header.stamp), self.candidate_age),
            (self.clearance_window.proof, stamp_ns(self.clearance_window.proof.value.checked_at), self.proof_age),
            (self.active_planner, stamp_ns(self.active_planner.value.header.stamp), self.status_age),
        )
        ages = {"vehicle": self.status_age, "odometry": self.odom_age}
        if self.require_battery or self.battery_seen:
            ages["battery"] = self.battery_age
        stamped = (
            (self.samples[name], stamp_ns(self.samples[name].value.header.stamp), age)
            for name, age in ages.items()
        )
        return min(min(stamp + age, now + sample.steady + age - steady_now)
                   for sample, stamp, age in (*samples, *stamped))

    def publish(self, safety, candidate, proof, vehicle, active, steady_now, inputs_deadline):
        now = stamp_ns(safety.header.stamp)
        if self.map_candidate is not None and safety.state == SafetyStatus.NORMAL:
            return
        identity = candidate.trajectory_id if candidate is not None else 0
        revision = candidate.map_revision if candidate is not None else 0
        if safety.state == SafetyStatus.NORMAL:
            denial = permission_denial(safety, candidate, proof, self.map.value.revision, now, self.proof_age)
        else:
            denial = safety.detail or "navigation recovery is pending"
        expires = 0
        if not denial:
            finish = stamp_ns(candidate.header.stamp) + stamp_ns(candidate.points[-1].time_from_start)
            expires = min(now + self.lease, stamp_ns(candidate.expires_at), finish, inputs_deadline,
                          self.source_deadline(now, steady_now))
            if expires <= now:
                denial = "candidate or clearance has reached its deadline"
                expires = 0
            elif not self.newer_grant_stamp(now):
                return
        permission = NavigationPermission(
            header=safety.header, trajectory_id=identity, map_revision=revision, granted=not denial,
            expires_at=Time(nanoseconds=expires).to_msg(), detail=denial,
        )
        self.last_grant = Received(permission, steady_now) if permission.granted else None
        published_at = monotonic_ns() if self.timing is not None else None
        self.permission.publish(permission)
        self.publish_response(safety, vehicle, active, steady_now)
        if self.timing is not None and self.timing.sample is not None:
            scope = self.timing.sample
            if denial:
                self.timing.finish("denied", denial, published_at=published_at)
            elif (identity, revision) == (scope["trajectory_id"], scope["map_revision"]):
                self.timing.finish("renewed", published_at=published_at)
            else:
                self.timing.finish("replaced", published_at=published_at)

    def publish_response(self, safety, vehicle, active, steady_now):
        state = safety.state
        response = SafeResponseRequest.NONE
        if active and not vehicle.failsafe:
            if state == SafetyStatus.STOP_REQUESTED:
                response = self.normal_response
            elif state == SafetyStatus.EMERGENCY:
                response = self.emergency_response
        if not response:
            if self.request is not None:
                self.responses.publish(SafeResponseRequest(header=safety.header))
                self.request = None
            return
        if self.request is None or self.request[0] != state:
            self.request_counter = max(time_ns(), self.request_counter + 1)
            expires = stamp_ns(safety.header.stamp) + self.response_age
            message = SafeResponseRequest(
                header=safety.header, request_id=self.request_counter, response=response,
                expires_at=Time(nanoseconds=expires).to_msg(), detail=safety.detail,
            )
            self.request = state, Received(message, steady_now)
        request = self.request[1]
        if (steady_now - request.steady < self.response_age
                and stamp_ns(safety.header.stamp) < stamp_ns(request.value.expires_at)):
            self.responses.publish(request.value)

    def reset_emergency(self, _, response):
        now = self.node.get_clock().now().nanoseconds
        steady_now = self.node.steady.now().nanoseconds
        _, _, stopped, emergency = self.vehicle_condition(now, steady_now)
        _, critical = self.battery_fault(now, steady_now)
        response.success = self.machine.reset(steady_now, stopped=stopped, emergency=emergency or critical)
        response.message = ("emergency cleared, revalidating navigation inputs" if response.success
                            else "requires a latched emergency, fresh exit from Offboard and no severe fault")
        return response
