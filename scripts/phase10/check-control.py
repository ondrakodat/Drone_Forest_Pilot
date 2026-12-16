"""Verify the isolated PX4 SITL command path with controlled corridors or live mapping."""

import argparse
from collections import Counter, deque
from copy import deepcopy
from itertools import product
import json
from math import atan2, ceil, cos, dist, floor, hypot, remainder, sin, tau
import os
import signal
import socket
from struct import pack
from statistics import median
from time import monotonic, monotonic_ns

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleCommandAck, VehicleLocalPosition, VehicleStatus
from px4_msgs.srv import VehicleCommand as CommandService
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.task import Future
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, PointCloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import ExplorationFeedback, ExplorationTarget, MissionStatus
from forestpilot_interfaces.msg import NavigationPermission, NavigationStatus, OccupancyGrid3D
from forestpilot_interfaces.msg import OccupancyVoxel, SafetyEvent, TrackedTarget, TrajectoryCandidate, TrajectoryPoint
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import intersects_box, swept_clearance, vehicle_padding
from forestpilot_mapping.snapshot import CellState, OccupancySnapshot, occupancy_message
from forestpilot_planning.local_motion import MotionLimits, Sample, rest_to_rest
from forestpilot_px4.telemetry import STATUS_TOPIC, versioned
from forestpilot_sensors.lidar import filter_xyz
from forestpilot_sensors.points import read_xyz
from prepared_course import COURSE_CHECKS, FOREST_CHECKS, endpoint, load_course, scenario_for, speed_profile
from prepared_course import occupancy_message as course_occupancy

BASE = "/forestpilot/verification/"
FOLLOW = "/forestpilot/follow_check/"
HOLD = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
LANDING_MODES = (VehicleStatus.NAVIGATION_STATE_AUTO_LAND, VehicleStatus.NAVIGATION_STATE_AUTO_RTL)
RETAINED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def gcs_heartbeat(sequence):
    """Encode the standard MAVLink 1 HEARTBEAT for the local headless test."""
    header = bytes((9, sequence, 255, 190, 0))
    payload = pack("<IBBBBB", 0, 6, 8, 0, 4, 3)  # GCS, no autopilot, active, protocol version.
    crc = 0xFFFF
    for byte in header + payload + bytes((50,)):  # CRC extra for HEARTBEAT.
        value = (byte ^ crc) & 0xFF
        value ^= (value << 4) & 0xFF
        crc = (crc >> 8) ^ (value << 8) ^ (value << 3) ^ (value >> 4)
    return bytes((0xFE,)) + header + payload + pack("<H", crc)


def trajectory_point(sample):
    x, y, z = sample.position
    qx, qy, qz, qw = sample.orientation
    vx, vy, vz = sample.velocity
    ax, ay, az = sample.acceleration
    return TrajectoryPoint(
        time_from_start=Duration(nanoseconds=sample.elapsed_ns).to_msg(),
        pose=Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=qw)),
        linear_velocity=Vector3(x=vx, y=vy, z=vz),
        linear_acceleration=Vector3(x=ax, y=ay, z=az),
    )


class Fixture:
    def __init__(self, node, gcs):
        self.node = node
        self.gcs = gcs
        self.heartbeat_sent = 0.0
        self.sequence = 0
        self.data = {}
        self.events = []
        self.mode_changes = []
        self.acknowledgements = []
        self.setpoints = []
        self.inhibited_at = None
        self.revalidation_samples = None
        self.revalidation_bindings = {}
        self.planner_lease_rejections = []
        self.planner_withdrawals = []
        self.offboard_inhibitions = []
        if os.environ.get("FORESTPILOT_TRACE_REVALIDATION") == "true":
            self.revalidation_samples = []
            node.create_subscription(String, BASE + "safety/revalidation_timing",
                                     lambda msg: self.revalidation_samples.append(json.loads(msg.data)), 10)
            node.create_subscription(String, BASE + "planning/lease_rejections",
                                     lambda msg: self.planner_lease_rejections.append(msg.data), 10)
            node.create_subscription(String, BASE + "planning/withdrawals",
                                     lambda msg: self.planner_withdrawals.append(msg.data), 10)
        self.revision = 100
        self.identity = 10
        self.plan = None
        self.map = node.create_publisher(OccupancyGrid3D, BASE + "mapping/occupancy", RETAINED)
        self.trajectory = node.create_publisher(TrajectoryCandidate, BASE + "planning/candidate", RETAINED)
        self.status = node.create_publisher(NavigationStatus, BASE + "planning/status", RETAINED)
        self.start = node.create_client(Trigger, BASE + "vehicle/start_offboard")
        self.px4 = node.create_client(CommandService, "/fmu/vehicle_command")
        for kind, topic, name, qos in (
            (Clock, "/clock", "clock", qos_profile_sensor_data),
            (Odometry, "/forestpilot/localization/odometry", "odometry", qos_profile_sensor_data),
            (BatteryState, "/forestpilot/vehicle/battery", "battery", qos_profile_sensor_data),
            (NavigationPermission, BASE + "safety/navigation_permission", "permission", 5),
        ):
            node.create_subscription(kind, topic, lambda msg, key=name: self.data.update({key: msg}), qos)
        node.create_subscription(VehicleStatus, STATUS_TOPIC, self.record_mode, qos_profile_sensor_data)
        node.create_subscription(VehicleCommandAck, "/fmu/out/vehicle_command_ack_v1",
                                 self.record_acknowledgement, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, BASE + "vehicle/offboard/diagnostics", self.diagnostics, 10)
        node.create_subscription(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", self.count, qos_profile_sensor_data)

    def diagnostics(self, message):
        info = message.status[0]
        values = {item.key: item.value for item in info.values}
        self.events.append((values, info.message))
        if self.revalidation_samples is not None and values.get("outcome") == "map_revalidated":
            self.revalidation_bindings[int(values["request_id"])] = monotonic_ns()
        if values.get("outcome") == "inhibited":
            self.inhibited_at = monotonic_ns()
            if "steady_now_ns" in values:
                self.offboard_inhibitions.append({**values, "detail": info.message,
                                                  "ros_now_ns": stamp_ns(message.header.stamp),
                                                  "probe_observed_steady_ns": self.inhibited_at})

    def report_revalidation_timings(self):
        for sample in self.revalidation_samples or ():
            sample["adapter_observed_ns"] = self.revalidation_bindings.get(sample["map_revision"])
            print(f"REVALIDATION_TIMING: {json.dumps(sample)}", flush=True)
        for sample in self.planner_lease_rejections:
            print(f"PLANNER_LEASE_REJECTION: {sample}", flush=True)
        for sample in self.planner_withdrawals:
            print(f"PLANNER_WITHDRAWAL: {sample}", flush=True)
        for sample in self.offboard_inhibitions:
            print(f"OFFBOARD_INHIBITION: {json.dumps(sample)}", flush=True)

    def count(self, _):
        self.setpoints.append(monotonic_ns())

    def record_mode(self, message):
        state = message.arming_state, message.nav_state, message.failsafe
        if not self.mode_changes or self.mode_changes[-1] != state:
            self.mode_changes.append(state)
        self.data["px4"] = message

    def record_acknowledgement(self, message):
        self.acknowledgements.append((message.command, message.result, message.target_component))

    def header(self):
        return Header(frame_id="odom", stamp=self.data["clock"].clock)

    def tick(self):
        now = monotonic()
        if now >= self.heartbeat_sent + 0.5:
            self.gcs.sendto(gcs_heartbeat(self.sequence), ("127.0.0.1", 18570))
            self.sequence = (self.sequence + 1) % 256
            self.heartbeat_sent = now
        if self.plan is not None:
            self.status.publish(NavigationStatus(
                header=self.header(), trajectory_id=self.plan.trajectory_id, map_revision=self.plan.map_revision,
                state=NavigationStatus.CANDIDATE_READY,
            ))

    def wait(self, condition, label, timeout=16):
        end = monotonic() + timeout
        next_tick = 0.0
        while monotonic() < end:
            if monotonic() >= next_tick:
                self.tick()
                next_tick = monotonic() + 0.07
            rclpy.spin_once(self.node, timeout_sec=0.04)
            result = condition()
            if result:
                return result
        status = self.data.get("px4")
        permission = self.data.get("permission")
        odometry = self.data.get("odometry")
        altitude = odometry.pose.pose.position.z if odometry else None
        speed = hypot(*xyz(odometry.twist.twist.linear)) if odometry else None
        mode = status.nav_state if status else None
        raise RuntimeError(f"{label}. PX4 mode={mode}, transitions={self.mode_changes[-12:]}, "
                           f"altitude={altitude}, speed={speed}, "
                           f"DDS acknowledgements={self.acknowledgements[-8:]}, "
                           f"permission={permission}, events={self.events[-12:]}")

    def call(self, service, request):
        if not service.wait_for_service(timeout_sec=8):
            raise RuntimeError(f"service {service.srv_name} is unavailable")
        future = service.call_async(request)
        return self.wait(lambda: future.result() if future.done() else None, service.srv_name)

    def command_request(self, code, **fields):
        return CommandService.Request(request=VehicleCommand(
            command=code, timestamp=stamp_ns(self.header().stamp) // 1000, target_system=1, target_component=1,
            source_system=1, source_component=190, from_external=True, **fields,
        ))

    def command(self, code, **fields):
        if not self.px4.wait_for_service(timeout_sec=8):
            raise RuntimeError("PX4 command service is unavailable")
        since = len(self.acknowledgements)
        request = self.command_request(code, **fields)
        future = self.px4.call_async(request)

        def accepted():
            if future.done():
                reply = future.result().reply
                assert reply.command == code and reply.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, reply
                return True
            for command, result, component in self.acknowledgements[since:]:
                if (command == code and component == request.request.source_component
                        and result != VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS):
                    assert result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, (command, result)
                    return True
            return False

        try:
            self.wait(accepted, f"no PX4 acknowledgement for command {code}")
        finally:
            if not future.done():
                self.px4.remove_pending_request(future)
                future.cancel()

    def land(self, *, timeout=60, **fields):
        status = self.data["px4"]
        if status.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
            return
        since = len(self.mode_changes)
        already_landing = status.nav_state in LANDING_MODES
        future = None
        code = VehicleCommand.VEHICLE_CMD_NAV_LAND
        if not already_landing:
            if not self.px4.service_is_ready():
                raise RuntimeError("PX4 command service is unavailable for landing")
            future = self.px4.call_async(self.command_request(code, **fields))

        def disarmed_after_landing():
            if future is not None and future.done():
                reply = future.result().reply
                assert reply.command == code and reply.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, reply
            entered = already_landing or any(mode in LANDING_MODES for _, mode, _ in self.mode_changes[since:])
            return entered and self.data["px4"].arming_state == VehicleStatus.ARMING_STATE_DISARMED

        try:
            self.wait(disarmed_after_landing, "SITL did not confirm landing and disarm", timeout=timeout)
        finally:
            if future is not None and not future.done():
                self.px4.remove_pending_request(future)
                future.cancel()

    def mode(self, mode, *, armed=True):
        status = self.data.get("px4")
        expected = VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED
        return status and status.arming_state == expected and status.nav_state == mode

    def stationary(self):
        if "odometry" not in self.data:
            return False
        vector = self.data["odometry"].twist.twist.linear
        return hypot(vector.x, vector.y, vector.z) < 0.12

    def confirm(self, mode, since):
        value = str(mode)
        return any(event["requested_mode"] == value and event["outcome"] == "confirmed"
                   for event, _ in self.events[since:])

    def confirmed_hold(self, since_event, since_ack):
        if not self.mode(HOLD):
            return False
        if self.confirm(HOLD, since_event):
            return True
        # A dropped paired service reply can still leave the broadcast ACK and mode telemetry.
        sent = any(event["requested_mode"] == str(HOLD) and event["outcome"] == "sent"
                   for event, _ in self.events[since_event:])
        accepted = (VehicleCommand.VEHICLE_CMD_DO_SET_MODE, VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, 1)
        return sent and accepted in self.acknowledgements[since_ack:]

    def candidate(self, distance, *, settle_ns=900_000_000):
        self.identity += 1
        header = self.header()
        self.map.publish(self.corridor())
        pose = self.data["odometry"].pose.pose
        p, q = pose.position, pose.orientation
        location, rotation = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        target = (location[0] + distance, location[1], location[2])
        self.play(stationary_leg(location, rotation, target, settle_ns), header)
        return location

    def corridor(self, occupied=None):
        self.revision += 1
        header = self.header()
        occupancy = OccupancyGrid3D(header=header, revision=self.revision, resolution=0.5, size=(12, 12, 10),
                                    origin=Point(x=-2.5, y=-2.5, z=0.5))
        occupancy.voxels = [OccupancyVoxel(index=cell, state=OccupancyVoxel.OCCUPIED if cell == occupied else OccupancyVoxel.FREE)
                            for cell in product(range(12), range(12), range(10))]
        return occupancy

    def publish_candidate(self, points, header):
        self.plan = timed_candidate(self.identity, self.revision, header, points)
        self.trajectory.publish(self.plan)

    def play(self, points, header):
        self.publish_candidate(points, header)
        self.wait(lambda: "permission" in self.data and self.data["permission"].granted
                  and self.data["permission"].trajectory_id == self.identity, "no safety lease")

    def start_priming(self):
        last_attempt = 0

        def fresh_permission():
            lease = self.data.get("permission")
            now = stamp_ns(self.header().stamp)
            if (lease is not None and lease.granted and lease.trajectory_id == self.identity
                    and last_attempt < stamp_ns(lease.header.stamp) <= now
                    and now + 20_000_000 < stamp_ns(lease.expires_at)):
                return stamp_ns(lease.header.stamp)
            return None

        for _ in range(5):
            last_attempt = fresh_permission() or self.wait(
                fresh_permission, "no current permission before the Offboard request", timeout=4,
            )
            response = self.call(self.start, Trigger.Request())
            if response.success:
                break
            assert response.message == "no fresh permission matches a trajectory", response.message
        else:
            raise RuntimeError("five Offboard requests arrived between positive leases")

    def enter(self):
        since, before = len(self.events), len(self.setpoints)
        self.start_priming()
        self.wait(lambda: self.mode(OFFBOARD) and self.confirm(OFFBOARD, since)
                  and len(self.setpoints) > before, "PX4 did not enter confirmed Offboard and consume a setpoint")

    def revalidate_during_priming(self):
        initial = self.candidate(0.35, settle_ns=2 * SECOND_NS)
        since = len(self.events)
        self.start_priming()
        assert self.mode(HOLD) and not self.setpoints, "priming must start in Hold without motion setpoints"
        revised = self.corridor((11, 11, 0))
        revised_at = monotonic_ns()
        self.map.publish(revised)

        def renewed_in_hold():
            return self.mode(HOLD) and not self.setpoints and any(
                item["outcome"] == "map_revalidated" and item["request_id"] == str(revised.revision)
                for item, _ in self.events[since:]
            )

        self.wait(renewed_in_hold, "adapter did not bind the new revision while priming in Hold", timeout=4)
        print(f"PRIMING_MAP: revision={revised.revision} "
              f"publish_to_binding_ms={(monotonic_ns() - revised_at) / 1e6:.2f}", flush=True)
        self.wait(lambda: self.mode(OFFBOARD) and self.confirm(OFFBOARD, since) and self.setpoints,
                  "PX4 did not enter confirmed Offboard after the revision change")
        self.wait(lambda: self.data["odometry"].pose.pose.position.x - initial[0] > 0.18,
                  "renewed candidate did not move PX4")
        endpoint = self.plan.points[-1].pose.position
        occupied = OccupancySnapshot(revised).point_index(xyz(endpoint))
        assert occupied is not None, "controlled endpoint is outside the occupancy fixture"
        blocked = self.corridor(occupied)
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        published = monotonic_ns()
        self.map.publish(blocked)
        self.wait(lambda: self.confirmed_hold(since_event, since_ack), "blocked revision did not return PX4 to Hold")
        assert not any(event["outcome"] == "map_revalidated" and event["request_id"] == str(blocked.revision)
                       for event, _ in self.events[since_event:])
        self.report_timing(published)
        self.plan = None
        print("PASS: motion started after confirmed Offboard and a blocked revision returned PX4 to Hold", flush=True)

    def withdraw(self):
        self.plan = None
        self.trajectory.publish(TrajectoryCandidate(header=self.header(), map_revision=self.revision))
        self.status.publish(NavigationStatus(header=self.header(), state=NavigationStatus.REJECTED,
                                             detail="controlled withdrawal of the current trajectory"))

    def report_timing(self, withdrawn_at):
        samples_at_hold = len(self.setpoints)
        quiet_until = monotonic() + 0.3
        self.wait(lambda: monotonic() >= quiet_until, "post-Hold observation",
                  timeout=2)
        assert len(self.setpoints) == samples_at_hold, "setpoints continued after confirmed Hold"
        assert self.inhibited_at is not None and self.inhibited_at >= withdrawn_at
        active = [stamp for stamp in self.setpoints if stamp < withdrawn_at]
        assert len(active) >= 5, "too few setpoints to measure interarrival"
        gaps = sorted((end - start) / 1e6 for start, end in zip(active, active[1:]))
        p99 = gaps[ceil(0.99 * len(gaps)) - 1]
        late = [stamp for stamp in self.setpoints if stamp >= withdrawn_at]
        last_after = (late[-1] - withdrawn_at) / 1e6 if late else 0
        print(f"TIMING: samples={len(active)} gap_p99_ms={p99:.2f} gap_max_ms={gaps[-1]:.2f} "
              f"withdraw_to_inhibited_ms={(self.inhibited_at - withdrawn_at) / 1e6:.2f} "
              f"late_setpoints={len(late)} withdraw_to_last_late_ms={last_after:.2f}", flush=True)


def xyz(point):
    return point.x, point.y, point.z


def timed_candidate(identity, revision, header, points):
    expires = stamp_ns(header.stamp) + stamp_ns(points[-1].time_from_start) + 500_000_000
    return TrajectoryCandidate(
        header=header, trajectory_id=identity, map_revision=revision, points=points,
        expires_at=Time(nanoseconds=expires).to_msg(),
    )


def orientation_yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stationary_leg(location, rotation, target, settle_ns, *, priming_ns=2_200_000_000, limits=None,
                   target_rotation=None):
    zero = (0.0, 0.0, 0.0)
    first = Sample(0, location, rotation, zero, zero)
    # Leave time for PX4 to receive a continuous heartbeat and confirm Offboard.
    hold = Sample(priming_ns, location, rotation, zero, zero)
    desired = rotation if target_rotation is None else target_rotation
    motion = rest_to_rest(hold, target, desired, MotionLimits() if limits is None else limits, slots=100)
    settle = Sample(motion[-1].elapsed_ns + settle_ns, target, motion[-1].orientation, zero, zero)
    return [trajectory_point(sample) for sample in (first, hold, *motion, settle)]


class CourseFixture(Fixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        self.layout = load_course(scenario=os.environ["FOREST_SCENARIO"])
        self.revision += 1
        self.prepared_map = course_occupancy(self.layout, self.revision)
        self.clearance = node.create_client(CheckClearance, BASE + "safety/check_clearance")

    def publish_course_map(self, header):
        self.prepared_map.header = header
        self.map.publish(self.prepared_map)

    def stop_after_course(self):
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        withdrawn_at = monotonic_ns()
        self.withdraw()
        self.wait(lambda: self.confirmed_hold(since_event, since_ack), "PX4 did not confirm Hold after the course")
        self.report_timing(withdrawn_at)

    def fly_course(self, check):
        routes = self.layout["test_map"]["routes"]
        route = routes[check]
        pose = self.data["odometry"].pose.pose
        location = xyz(pose.position)
        assert hypot(*location[:2]) <= 0.12, f"course takeoff drifted from the pad: {location}"
        target = endpoint(route, location)
        rotation = (*xyz(pose.orientation), pose.orientation.w)
        print(f"COURSE_PLAN: {check} start={tuple(round(axis, 3) for axis in location)} "
              f"target={tuple(round(axis, 3) for axis in target)}", flush=True)
        self.identity += 1
        header = self.header()
        self.publish_course_map(header)
        self.publish_candidate(stationary_leg(location, rotation, target, 3 * SECOND_NS), header)

        def decided():
            lease = self.data.get("permission")
            return (lease is not None and (lease.trajectory_id, lease.map_revision) == (self.identity, self.revision)
                    and (lease.granted if route["clear"] else not lease.granted and "occupied voxel" in lease.detail))

        self.wait(decided, f"supervisor did not report the expected result for {check}")
        proof = self.call(self.clearance, CheckClearance.Request(candidate=self.plan))
        expected = CheckClearance.Response.CLEAR if route["clear"] else CheckClearance.Response.OCCUPIED
        assert (proof.trajectory_id, proof.map_revision, proof.result) == (self.identity, self.revision, expected), proof
        if not route["clear"]:
            lower = endpoint(routes[route["clear_alternative"]], location)
            assert lower[:2] == target[:2] and lower[2] < target[2]
            comparison = deepcopy(self.plan)
            comparison.trajectory_id += 1
            comparison.points = stationary_leg(location, rotation, lower, 3 * SECOND_NS)
            clear_below = self.call(self.clearance, CheckClearance.Request(candidate=comparison))
            assert (clear_below.trajectory_id, clear_below.map_revision, clear_below.result) == (
                comparison.trajectory_id, self.revision, CheckClearance.Response.CLEAR,
            ), clear_below
            since_mode = len(self.mode_changes)
            response = self.call(self.start, Trigger.Request())
            assert not response.success, response
            quiet_until = monotonic() + 0.3
            self.wait(lambda: monotonic() >= quiet_until, "observe Hold after refusing the blocked route", timeout=2)
            assert self.mode(HOLD) and not self.setpoints
            assert all(mode != OFFBOARD for _, mode, _ in self.mode_changes[since_mode:])
            print(f"PASS: {check} cleared the lower route at the same XY, rejected the higher route "
                  f"and withheld all setpoints ({proof.detail})", flush=True)
            return

        self.enter()
        planned_offset = tuple(end - start for start, end in zip(location, target))
        min_y = route.get("min_y", float("-inf"))

        def arrived():
            current = xyz(self.data["odometry"].pose.pose.position)
            if self.inhibited_at is not None:
                raise RuntimeError(f"{check} lost motion permission before reaching the endpoint at {current}")
            advanced = all(abs(delta) < 0.05 or (position - start) * delta >= 0.6 * delta ** 2
                           for start, position, delta in zip(location, current, planned_offset))
            return self.mode(OFFBOARD) and advanced and current[1] >= min_y and dist(current, target) <= 0.08

        self.wait(arrived, f"PX4 did not reach the fixed {check} endpoint")
        final = xyz(self.data["odometry"].pose.pose.position)
        measured_offset = tuple(round(end - start, 3) for start, end in zip(location, final))
        self.stop_after_course()
        print(f"PASS: {check} measured delta_xyz={measured_offset} m, "
              f"position error={dist(final, target):.3f} m", flush=True)


class SpeedFixture(CourseFixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        node.create_subscription(VehicleLocalPosition, versioned("/fmu/out/vehicle_local_position", VehicleLocalPosition),
                                 lambda msg: self.data.update(local=msg), qos_profile_sensor_data)

    def fly_course(self, check):
        pose = self.data["odometry"].pose.pose
        start = xyz(pose.position)
        assert hypot(*start[:2]) < 0.12
        target = endpoint(self.layout["test_map"]["routes"][check], start)
        rotation = (*xyz(pose.orientation), pose.orientation.w)
        zero = (0., 0., 0.)
        samples = [Sample(0, start, rotation, zero, zero)]
        for i in range(101):
            x, v, a = speed_profile(i / 5)
            samples.append(Sample(3 * SECOND_NS + i * 200_000_000, (start[0] + x, *start[1:]),
                                  rotation, (v, 0., 0.), (a, 0., 0.)))
        samples.append(Sample(29 * SECOND_NS, target, rotation, zero, zero))
        self.identity += 1
        header = self.header()
        self.publish_course_map(header)
        self.play([trajectory_point(sample) for sample in samples], header)
        self.enter()
        observations = []
        local = self.wait(lambda: self.data.get("local"), "missing PX4 local position")

        def arrived():
            msg = self.data["odometry"]
            t = (stamp_ns(msg.header.stamp) - stamp_ns(header.stamp)) / SECOND_NS - 3
            point = xyz(msg.pose.pose.position)
            if self.inhibited_at is not None:
                raise RuntimeError(f"speed track inhibited at {t:.2f} s, position {point}, "
                                   f"speed {hypot(*xyz(msg.twist.twist.linear)):.2f} m/s, "
                                   f"permission: {self.data['permission'].detail}, event: {self.events[-1:]}")
            if t >= 0 and (not observations or t > observations[-1][0]):
                x, v, _ = speed_profile(min(t, 20))
                if not observations or int(t * 4) != int(observations[-1][0] * 4):
                    px = self.data["local"]
                    print(f"TRACK t={t:.2f} px={px.y-local.y-x:.2f} py={local.x-px.x:.2f} yaw={px.heading:.3f} "
                          f"dx={point[0]-start[0]-x:.3f} dy={point[1]-start[1]:.3f} "
                          f"dz={point[2]-start[2]:.3f} dv={hypot(*xyz(msg.twist.twist.linear))-v:.3f}", flush=True)
                observations.append((t, monotonic(), point[0], abs(point[1] - start[1]), abs(point[0] - start[0] - x)))
            return t >= 20 and self.mode(OFFBOARD) and dist(point, target) < 0.6 and self.stationary()

        self.wait(arrived, "speed track did not settle at 100 m", timeout=45)
        self.stop_after_course()
        cruise = [row for row in observations if 8 <= row[0] <= 12]
        assert len(cruise) >= 2 and cruise[-1][0] - cruise[0][0] >= 3.8
        kmh = 3.6 * (cruise[-1][2] - cruise[0][2]) / (cruise[-1][0] - cruise[0][0])
        rate = (observations[-1][0] - observations[0][0]) / (observations[-1][1] - observations[0][1])
        print("SPEED_TRACK: " + json.dumps({"cruise_kmh": round(kmh, 3), "real_time_factor": round(rate, 4),
                                            "max_lateral_error_m": round(max(r[3] for r in observations), 3),
                                            "max_longitudinal_error_m": round(max(r[4] for r in observations), 3),
                                            "distance_m": round(observations[-1][2] - start[0], 3)}), flush=True)
        assert abs(kmh - 30) <= 0.5 and 0.98 <= rate <= 1.02, "speed or real-time factor outside tolerance"


class CourseChainFixture(CourseFixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        self.successors = node.create_publisher(TrajectoryCandidate, BASE + "planning/successor", 1)
        self.trace_origin = None
        self.trace = []
        self.course_limits = MotionLimits(max_speed_mps=0.3, max_acceleration_mps2=0.4)
        self.checkpoint_tolerance = 0.14
        self.heading_tolerance = None
        self.minimum_path_distance = 0.0
        self.observed_headings = []

    def leg_rotation(self, origin, target, rotation):
        return rotation

    def tick(self):
        super().tick()
        if self.trace_origin is not None and self.mode(OFFBOARD):
            message = self.data["odometry"]
            elapsed = stamp_ns(message.header.stamp) - self.trace_origin
            if not self.trace or elapsed > self.trace[-1][0]:
                self.trace.append((elapsed, xyz(message.pose.pose.position)))

    def wait_at_checkpoint(self, origin, target, measured_start):
        motion_finished = stamp_ns(self.plan.header.stamp) + stamp_ns(self.plan.points[-2].time_from_start)
        dx, dy, dz = (end - start for start, end in zip(origin, target))
        direction = 1 if dz > 0 else -1
        vertical_remaining = (target[2] - measured_start[2]) * direction
        minimum_height_change = max(0.04, 0.5 * vertical_remaining)
        desired_heading = orientation_yaw(self.plan.points[-1].pose.orientation)

        def reached():
            odometry = self.data["odometry"]
            position = xyz(odometry.pose.pose.position)
            if self.inhibited_at is not None:
                raise RuntimeError(f"trajectory permission expired at {position} before {target}")
            x, y, z = (axis - start for axis, start in zip(position, measured_start))
            advanced = (x * dx + y * dy >= 0.6 * (dx ** 2 + dy ** 2)
                        and (dz == 0 or z * direction >= minimum_height_change))
            heading = orientation_yaw(odometry.pose.pose.orientation)
            aligned = (self.heading_tolerance is None
                       or abs(remainder(heading - desired_heading, tau)) <= self.heading_tolerance)
            if (self.mode(OFFBOARD) and stamp_ns(odometry.header.stamp) >= motion_finished
                    and advanced and aligned and dist(position, target) <= self.checkpoint_tolerance
                    and self.stationary()):
                self.observed_headings.append(round(heading, 3))
                return position
            return None

        motion_left = (motion_finished - stamp_ns(self.header().stamp)) / SECOND_NS
        return self.wait(reached, f"PX4 did not settle at the 3D checkpoint {target}",
                         timeout=max(8, motion_left + 5))

    def stage_leg(self, origin, rotation, target):
        self.identity += 1
        points = stationary_leg(origin, rotation, target, 4 * SECOND_NS, priming_ns=450_000_000,
                                limits=self.course_limits, target_rotation=self.leg_rotation(origin, target, rotation))
        candidate = timed_candidate(self.identity, self.revision, self.header(), points)
        self.successors.publish(candidate)
        return candidate

    def fly_course(self, check):
        offsets = self.layout["test_map"]["routes"][check]["waypoint_offsets_xyz"]
        pose = self.data["odometry"].pose.pose
        start = xyz(pose.position)
        route = [tuple(axis + offset for axis, offset in zip(start, waypoint)) for waypoint in offsets]
        rotation = (*xyz(pose.orientation), pose.orientation.w)
        assert hypot(*start[:2]) <= 0.12, f"course takeoff drifted from the pad: {start}"
        observed, handoffs_ms = [], []
        try:
            self.traverse(start, route, rotation, observed, handoffs_ms)
        finally:
            report = {
                "waypoints_m": [start, *route],
                "observed_checkpoints_m": observed,
                "checkpoint_errors_m": [
                    round(dist(position, target), 3) for position, target in zip(observed, route)
                ],
                "vertical_displacements_m": [
                    round(position[2] - previous[2], 3)
                    for previous, position in zip([start, *observed], observed)
                ],
                "handoffs_ms": handoffs_ms,
                "net_displacement_m": round(dist(start, observed[-1]), 3) if observed else 0.0,
                "checkpoint_distance_m": round(sum(dist(a, b) for a, b in zip([start, *observed], observed)), 3),
                "observed_headings_rad": self.observed_headings,
                "odometry": self.trace,
            }
            print("COURSE_CHAIN: " + json.dumps(report), flush=True)
        print(f"PASS: {len(route)} 3D legs covered {report['checkpoint_distance_m']:.3f} m "
              f"between measured checkpoints with {len(handoffs_ms)} in-flight handoffs",
              flush=True)

    def traverse(self, start, route, rotation, observed, handoffs_ms):
        header = self.header()
        self.publish_course_map(header)
        self.play(stationary_leg(start, rotation, route[0], 4 * SECOND_NS, limits=self.course_limits,
                                 target_rotation=self.leg_rotation(start, route[0], rotation)), header)
        self.trace_origin = stamp_ns(header.stamp)
        self.enter()
        modes_since = len(self.mode_changes)
        observed.append(self.wait_at_checkpoint(start, route[0], start))

        # A proposed altitude jump must leave the independently cleared incumbent active.
        x, y, z = route[0]
        q = self.plan.points[-1].pose.orientation
        discontinuous = self.stage_leg((x, y, z + 0.20), (*xyz(q), q.w), route[1])
        checked_at = monotonic() + 0.35
        self.wait(lambda: monotonic() >= checked_at, "observe rejection of the altitude jump", timeout=2)
        lease = self.data["permission"]
        assert lease.granted and lease.trajectory_id == self.plan.trajectory_id and self.mode(OFFBOARD), lease
        assert not any(event["outcome"] == "handoff" and event["request_id"] == str(discontinuous.trajectory_id)
                       for event, _ in self.events)
        print("PASS: an altitude jump left the incumbent lease and Offboard intact", flush=True)

        for origin, target in zip(route, route[1:]):
            started = monotonic_ns()
            q = self.plan.points[-1].pose.orientation
            successor = self.stage_leg(origin, (*xyz(q), q.w), target)
            self.wait(lambda: any(event["outcome"] == "handoff" and event["request_id"] == str(successor.trajectory_id)
                                  for event, _ in self.events), "PX4 did not activate an authorized 3D successor",
                      timeout=2)
            handoffs_ms.append(round((monotonic_ns() - started) / 1e6, 2))
            self.plan = successor
            observed.append(self.wait_at_checkpoint(origin, target, observed[-1]))

        assert self.mode(OFFBOARD) and not self.mode_changes[modes_since:]
        assert dist(start, observed[-1]) >= 0.85 * dist(start, route[-1])
        assert sum(dist(a, b) for a, b in zip([start, *observed], observed)) >= self.minimum_path_distance
        self.stop_after_course()


class ForestCourseFixture(CourseChainFixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        self.course_limits = MotionLimits(max_speed_mps=0.35, max_acceleration_mps2=0.35)
        self.checkpoint_tolerance = 0.30
        self.heading_tolerance = 0.22
        self.minimum_path_distance = 10.0

    def leg_rotation(self, origin, target, rotation):
        heading = atan2(target[1] - origin[1], target[0] - origin[0])
        return 0.0, 0.0, sin(heading / 2), cos(heading / 2)

    def traverse(self, start, route, rotation, observed, handoffs_ms):
        for index, (origin, target) in enumerate(zip([start, *route], route), start=1):
            self.wait(lambda: self.mode(HOLD) and self.stationary(),
                      "PX4 did not settle in Hold before the next forest leg")
            pose = self.data["odometry"].pose.pose
            actual = xyz(pose.position)
            q = pose.orientation
            rotation = (*xyz(q), q.w)
            self.identity += 1
            self.revision += 1
            self.prepared_map.revision = self.revision
            self.inhibited_at = None
            self.setpoints.clear()
            header = self.header()
            if self.trace_origin is None:
                self.trace_origin = stamp_ns(header.stamp)
            self.publish_course_map(header)
            points = stationary_leg(actual, rotation, target, 4 * SECOND_NS, priming_ns=3_600_000_000,
                                    limits=self.course_limits,
                                    target_rotation=self.leg_rotation(origin, target, rotation))
            self.play(points, header)
            self.enter()
            observed.append(self.wait_at_checkpoint(origin, target, actual))
            since_event = len(self.events)
            self.stop_after_course()
            self.wait(lambda: self.mode(HOLD) and any(
                event["requested_mode"] == str(HOLD) and event["outcome"] in ("confirmed", "timeout")
                for event, _ in self.events[since_event:]
            ), "the preceding Hold command did not finish in the adapter", timeout=5)
            print(f"PASS: forest checkpoint {index} reached and PX4 confirmed Hold", flush=True)

        measured = sum(dist(a, b) for a, b in zip([start, *observed], observed))
        assert measured >= self.minimum_path_distance, f"forest route covered {measured:.3f} m"


def with_priming(points):
    """Insert stationary time after braking, preserving the planner's motion samples."""
    held = deepcopy(points)
    rest = next((index for index, point in enumerate(held)
                 if not any((*xyz(point.linear_velocity), *xyz(point.linear_acceleration)))), None)
    if rest is None or rest == len(held) - 1:
        raise RuntimeError("the planned leg did not include a stationary start to its approach")
    hold_ns = 2_200_000_000
    hold = deepcopy(held[rest])
    hold.time_from_start = Duration(nanoseconds=stamp_ns(hold.time_from_start) + hold_ns).to_msg()
    for point in held[rest + 1:]:
        point.time_from_start = Duration(nanoseconds=stamp_ns(point.time_from_start) + hold_ns).to_msg()
    settle = deepcopy(held[-1])
    # Keep a valid stationary tail while the test waits for the track watchdog.
    settle.time_from_start = Duration(nanoseconds=stamp_ns(settle.time_from_start) + 3_000_000_000).to_msg()
    return [*held[:rest + 1], hold, *held[rest + 1:], settle]


class FollowFixture(Fixture):
    def __init__(self, node, gcs, scope=FOLLOW):
        super().__init__(node, gcs)
        self.tracks = node.create_publisher(TrackedTarget, scope + "follow/track", 1)
        self.follow_map = self.map if scope == BASE else node.create_publisher(
            OccupancyGrid3D, scope + "mapping/occupancy", RETAINED,
        )
        self.target_origin = None
        self.target_initial_distance = 3.1
        self.target_travel = 0.55
        self.motion_started = None
        self.goal_withdrawn_at = None
        node.create_subscription(ExplorationTarget, scope + "follow/target", self.record_goal, RETAINED)
        node.create_subscription(TrajectoryCandidate, scope + "planning/candidate", self.record_candidate, RETAINED)

    def record_goal(self, goal):
        self.data["follow_goal"] = goal
        if not goal.target_id and self.plan is not None:
            self.goal_withdrawn_at = monotonic_ns()
            self.withdraw()

    def record_candidate(self, message):
        self.data["follow_candidate"] = message

    def track_header(self):
        return self.header()

    def tick(self):
        super().tick()
        if self.target_origin is not None:
            header = self.track_header()
            if header is None:
                return
            elapsed = ((stamp_ns(header.stamp) - self.motion_started) / SECOND_NS
                       if self.motion_started is not None else 0.0)
            x, y, z = self.target_origin
            self.tracks.publish(TrackedTarget(
                header=header, target_id=7, valid=True,
                position=Point(x=x + self.target_initial_distance + min(self.target_travel, max(0.0, elapsed) * 0.65),
                               y=y, z=z),
            ))

    def follow(self):
        initial = xyz(self.data["odometry"].pose.pose.position)
        occupancy = self.corridor()
        self.map.publish(occupancy)
        self.follow_map.publish(occupancy)
        self.target_origin = initial
        settled = monotonic() + 0.5
        self.wait(lambda: monotonic() >= settled, "observe the close target")
        assert not self.data.get("follow_goal") or not self.data["follow_goal"].target_id
        self.motion_started = stamp_ns(self.header().stamp)

        def candidate():
            message = self.data.get("follow_candidate")
            if message and message.trajectory_id and message.map_revision == occupancy.revision:
                first, last = xyz(message.points[0].pose.position), xyz(message.points[-1].pose.position)
                if last[0] - first[0] >= 0.27 and dist(first, last) <= 0.36:
                    return message
            return None

        planned = self.wait(candidate, "follower did not generate a bounded eastward approach")
        assert self.data["follow_goal"].target_id == 7
        self.identity += 1
        self.play(with_priming(planned.points), self.header())
        self.enter()
        self.wait(lambda: self.data["odometry"].pose.pose.position.x - initial[0] > 0.18,
                  "Gazebo did not report movement towards the selected track")
        moved = self.data["odometry"].pose.pose.position.x - initial[0]
        assert self.goal_withdrawn_at is None and self.mode(OFFBOARD), "follow was withdrawn before the track was lost"
        finish = stamp_ns(self.plan.header.stamp) + stamp_ns(self.plan.points[-1].time_from_start)
        assert finish - stamp_ns(self.header().stamp) > SECOND_NS, "too little trajectory time remains to test track loss"
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        stopped_at = monotonic_ns()
        self.target_origin = None
        self.wait(lambda: self.goal_withdrawn_at is not None, "the follower did not withdraw its expired track")
        self.wait(lambda: self.confirmed_hold(since_event, since_ack), "track loss did not cause confirmed Hold")
        self.report_timing(self.goal_withdrawn_at)
        print(f"PASS: PX4 moved {moved:.2f} m towards the simulated target, then confirmed Hold after track loss", flush=True)
        print(f"FOLLOW_TIMING: loss_to_goal_withdrawal_ms={(self.goal_withdrawn_at - stopped_at) / 1e6:.2f} "
              f"loss_to_inhibited_ms={(self.inhibited_at - stopped_at) / 1e6:.2f}", flush=True)


class HandoffFixture(Fixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        self.successors = node.create_publisher(TrajectoryCandidate, BASE + "planning/successor", 1)

    def successor(self, identity, shift, distance):
        reference = self.plan.points[-1].pose
        x, y, z = xyz(reference.position)
        q = reference.orientation
        origin = x + shift, y, z
        zero = (0.0, 0.0, 0.0)
        first = Sample(0, origin, (q.x, q.y, q.z, q.w), zero, zero)
        motion = rest_to_rest(first, (origin[0] + distance, y, z), first.orientation, MotionLimits(), slots=100)
        final = motion[-1]
        settle = Sample(final.elapsed_ns + 2 * SECOND_NS, final.position, final.orientation, zero, zero)
        header = self.header()
        return TrajectoryCandidate(
            header=header, trajectory_id=identity, map_revision=self.revision,
            expires_at=Time(nanoseconds=stamp_ns(header.stamp) + settle.elapsed_ns + 500_000_000).to_msg(),
            points=[trajectory_point(sample) for sample in (first, *motion, settle)],
        )

    def handoff(self):
        initial = self.candidate(0.0, settle_ns=3 * SECOND_NS)
        self.enter()
        modes_since = len(self.mode_changes)
        events_since = len(self.events)
        self.successors.publish(self.successor(self.identity + 1, 0.25, 0.0))
        recheck_at = monotonic() + 0.5
        self.wait(lambda: monotonic() >= recheck_at, "observe rejection of discontinuous successor", timeout=2)
        lease = self.data["permission"]
        assert self.mode(OFFBOARD) and lease.granted and lease.trajectory_id == self.identity, lease
        print("PASS: a discontinuous successor left the incumbent lease and Offboard intact", flush=True)

        approved = self.successor(self.identity + 2, 0.0, 0.32)
        started = monotonic_ns()
        self.successors.publish(approved)
        self.wait(lambda: self.data["permission"].granted
                  and self.data["permission"].trajectory_id == approved.trajectory_id,
                  "safety did not independently approve the successor", timeout=4)
        self.plan = approved
        self.wait(lambda: any(event["outcome"] == "handoff" and event["request_id"] == str(approved.trajectory_id)
                              for event, _ in self.events[events_since:]), "adapter did not activate the successor", timeout=4)
        activated = monotonic_ns()
        self.wait(lambda: self.data["odometry"].pose.pose.position.x - initial[0] > 0.14,
                  "Gazebo did not report successor motion", timeout=12)
        assert not self.mode_changes[modes_since:] and self.mode(OFFBOARD)
        moved = self.data["odometry"].pose.pose.position.x - initial[0]
        print(f"PASS: PX4 stayed in Offboard and moved {moved:.2f} m on the independently approved successor", flush=True)
        print(f"HANDOFF_TIMING: proposal_to_activation_ms={(activated - started) / 1e6:.2f}", flush=True)

        end = stamp_ns(approved.header.stamp) + stamp_ns(approved.points[-1].time_from_start)
        assert end - stamp_ns(self.header().stamp) > SECOND_NS, "too little trajectory time remains to test map supersession"
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        superseded_at = monotonic_ns()
        self.map.publish(self.corridor())
        self.wait(lambda: self.confirmed_hold(since_event, since_ack), "new map revision did not cause confirmed Hold")
        assert not self.data["permission"].granted
        self.report_timing(superseded_at)
        print("PASS: map revision change withdrew authority and PX4 confirmed Hold", flush=True)


class PlannerFollowFixture(FollowFixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs, scope=BASE)
        # Exercise handoff after a full initial step, with stand-off transitions covered separately.
        self.target_initial_distance = 3.55
        self.target_travel = 1.1
        self.generated = {}
        node.create_subscription(TrajectoryCandidate, BASE + "planning/successor",
                                 lambda msg: self.generated.update({msg.trajectory_id: msg}), 1)
        node.create_subscription(NavigationStatus, BASE + "planning/status",
                                 lambda msg: self.data.update(planner_status=msg), RETAINED)

    def revalidate_map(self, active):
        identity = active.trajectory_id
        self.wait(lambda: self.data.get("planner_status") and self.data["planner_status"].trajectory_id == identity,
                  "planner did not report the active successor")
        for cell in ((0, 0, 0), (11, 11, 0)):
            revised = self.corridor(cell)
            previous = len(self.events)
            started = monotonic_ns()
            self.map.publish(revised)

            def revalidated():
                lease = self.data.get("permission")
                status = self.data.get("planner_status")
                return (lease and lease.granted and lease.trajectory_id == identity and lease.map_revision == revised.revision
                        and status and status.trajectory_id == identity and status.map_revision == revised.revision
                        and any(event["outcome"] == "map_revalidated" and event["request_id"] == str(revised.revision)
                                for event, _ in self.events[previous:]))

            self.wait(revalidated, "clear map revision did not renew the exact executing trajectory", timeout=4)
            print(f"MAP_TIMING: revision={revised.revision} publish_to_revalidation_ms={(monotonic_ns() - started) / 1e6:.2f}",
                  flush=True)
        print("PASS: two occupancy changes outside the flight envelope kept the same executing trajectory", flush=True)

    def fly_planner_follow(self, *, revalidate=False):
        initial = xyz(self.data["odometry"].pose.pose.position)
        self.map.publish(self.corridor())
        self.target_origin = initial
        self.motion_started = stamp_ns(self.header().stamp)

        def first_candidate():
            message = self.data.get("follow_candidate")
            lease = self.data.get("permission")
            now = stamp_ns(self.header().stamp)
            if (message and message.trajectory_id and message.map_revision == self.revision
                    and lease and lease.granted and lease.trajectory_id == message.trajectory_id
                    and lease.map_revision == message.map_revision
                    and 0 < stamp_ns(lease.header.stamp) <= now
                    and now + 20_000_000 < stamp_ns(lease.expires_at)):
                return message
            return None

        first = self.wait(first_candidate, "planner and supervisor did not agree on an authorized initial follow leg")
        self.identity = first.trajectory_id
        self.enter()
        modes_since = len(self.mode_changes)

        def activated_successor():
            return next((self.generated[int(event["request_id"])] for event, _ in self.events
                         if event["outcome"] == "handoff" and int(event["request_id"]) in self.generated), None)

        next_candidate = self.wait(activated_successor, "planner did not generate an authorized successor", timeout=22)
        assert next_candidate.map_revision == self.revision
        if revalidate:
            self.revalidate_map(next_candidate)
        first_end = first.points[-1].pose.position.x
        self.wait(lambda: self.data["odometry"].pose.pose.position.x > first_end + 0.1,
                  "Gazebo did not report progress past the first planner leg", timeout=12)
        assert self.mode(OFFBOARD) and not self.mode_changes[modes_since:]
        initial_x = first.points[0].pose.position.x
        moved = self.data["odometry"].pose.pose.position.x - initial_x
        print(f"PASS: two planner-generated follow legs moved PX4 {moved:.2f} m without leaving Offboard", flush=True)

        end = stamp_ns(next_candidate.header.stamp) + stamp_ns(next_candidate.points[-1].time_from_start)
        assert end - stamp_ns(self.header().stamp) > SECOND_NS, "too little trajectory time remains to test map supersession"
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        blocked = None
        if revalidate:
            endpoint = xyz(next_candidate.points[-1].pose.position)
            blocked = tuple(floor((position - origin) / 0.5) for position, origin in zip(endpoint, (-2.5, -2.5, 0.5)))
        superseded_at = monotonic_ns()
        self.map.publish(self.corridor(blocked))
        self.wait(lambda: self.confirmed_hold(since_event, since_ack), "new map revision did not cause confirmed Hold")
        if revalidate:
            assert not any(event["outcome"] == "map_revalidated" and event["request_id"] == str(self.revision)
                           for event, _ in self.events[since_event:])
        self.report_timing(superseded_at)
        self.target_origin = None
        print("PASS: changing the map revoked the executing planner-generated follow leg", flush=True)


class PendingMapFixture(HandoffFixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        self.interrupt_id = None
        self.interrupted = None
        self.grants = set()
        self.release = Future()
        self.rebound_revision = None
        self.late_proof_returned = False
        group = ReentrantCallbackGroup()
        self.clearance_impl = node.create_client(CheckClearance, BASE + "safety/check_clearance_impl", callback_group=group)
        node.create_service(CheckClearance, BASE + "safety/check_clearance", self.forward_clearance, callback_group=group)
        node.create_subscription(NavigationPermission, BASE + "safety/navigation_permission", self.record_permission, 5)

    def record_permission(self, lease):
        if lease.granted:
            self.grants.add((lease.trajectory_id, lease.map_revision))

    async def forward_clearance(self, request, response):
        if not self.clearance_impl.service_is_ready():
            response.result = CheckClearance.Response.MAP_UNAVAILABLE
            response.detail = "independent clearance service is unavailable"
            return response
        candidate = request.candidate
        if self.interrupted is None and candidate.trajectory_id == self.interrupt_id:
            self.interrupted = candidate
            proof = await self.clearance_impl.call_async(request)
            if proof.result != CheckClearance.Response.CLEAR or proof.map_revision != candidate.map_revision:
                raise RuntimeError("could not obtain a real CLEAR response to delay")
            harmless = self.corridor((0, 0, 0))
            self.rebound_revision = harmless.revision
            self.map.publish(harmless)
            await self.release
            self.late_proof_returned = True
            return proof
        return await self.clearance_impl.call_async(request)

    def tick(self):
        super().tick()
        scope = self.identity, self.rebound_revision
        if self.rebound_revision is not None and scope in self.grants and not self.release.done():
            self.release.set_result(None)

    def interrupt_handoff(self):
        initial = self.candidate(0.0, settle_ns=4 * SECOND_NS)
        self.enter()
        modes_since = len(self.mode_changes)
        self.interrupt_id = self.identity + 1
        self.successors.publish(self.successor(self.interrupt_id, 0.0, 0.32))
        self.wait(lambda: self.late_proof_returned and any(
            event["outcome"] == "map_revalidated" and event["request_id"] == str(self.rebound_revision)
            for event, _ in self.events
        ), "the obsolete proof was not released after the incumbent map update", timeout=6)
        assert self.interrupted is not None
        assert self.rebound_revision > self.interrupted.map_revision
        self.plan.map_revision = self.rebound_revision
        replacement = self.successor(self.interrupt_id + 1, 0.0, 0.32)
        self.successors.publish(replacement)
        self.wait(lambda: (replacement.trajectory_id, replacement.map_revision) in self.grants,
                  "the replacement did not receive clearance on the new revision", timeout=4)
        self.plan = replacement
        self.wait(lambda: any(event["outcome"] == "handoff" and event["request_id"] == str(replacement.trajectory_id)
                              for event, _ in self.events), "the replacement did not activate", timeout=4)
        self.wait(lambda: self.data["odometry"].pose.pose.position.x - initial[0] > 0.14,
                  "Gazebo did not report movement on the replacement", timeout=12)
        assert self.mode(OFFBOARD) and not self.mode_changes[modes_since:]
        assert all(identity != self.interrupted.trajectory_id for identity, _ in self.grants)
        assert not any(event["outcome"] == "handoff" and event["request_id"] == str(self.interrupted.trajectory_id)
                       for event, _ in self.events)
        print("PASS: a delayed CLEAR on the superseded revision never authorized the old successor", flush=True)
        print("PASS: a replacement on the renewed map revision moved PX4 without leaving Offboard", flush=True)
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        withdrawn_at = monotonic_ns()
        self.withdraw()
        self.wait(lambda: self.confirmed_hold(since_event, since_ack), "withdrawal after replacement did not cause Hold")
        self.report_timing(withdrawn_at)


class PendingOffboardMapFixture(Fixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        self.offboard_reply = None
        self.release_reply = Future()
        self.offboard_attempts = 0
        self.hold_all_offboard_replies = False
        self.offboard_transitions = {}
        group = ReentrantCallbackGroup()
        node.create_service(CommandService, BASE + "vehicle/command_proxy", self.forward_command,
                            callback_group=group)
        node.create_subscription(VehicleLocalPosition, versioned("/fmu/out/vehicle_local_position", VehicleLocalPosition),
                                 lambda msg: self.data.update(px4_local=msg), qos_profile_sensor_data)

    def diagnostics(self, message):
        observed = monotonic_ns()
        super().diagnostics(message)
        values, _ = self.events[-1]
        if values.get("requested_mode") == str(OFFBOARD):
            self.offboard_transitions.setdefault(values["outcome"], observed)

    def report_revalidation_timings(self):
        super().report_revalidation_timings()
        sent = self.offboard_transitions.get("sent")
        if sent is None:
            return
        waits = {label: round((self.offboard_transitions[outcome] - sent) / 1e6, 2)
                 for outcome, label in (("retried", "sent_to_retry_ms"), ("confirmed", "sent_to_confirmed_ms"),
                                        ("timeout", "sent_to_timeout_ms"))
                 if outcome in self.offboard_transitions}
        if self.setpoints:
            waits["sent_to_first_setpoint_ms"] = round((self.setpoints[0] - sent) / 1e6, 2)
        if waits:
            print(f"OFFBOARD_RETRY_TIMING: {json.dumps(waits)}", flush=True)

    async def forward_command(self, request, response):
        if not self.px4.service_is_ready():
            return response
        command = request.request
        hold_reply = False
        if command.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE and command.param2 == 6.0:
            self.offboard_attempts += 1
            hold_reply = self.offboard_attempts == 1 or self.hold_all_offboard_replies
        response = await self.px4.call_async(request)
        if hold_reply:
            assert response.reply.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, response.reply
            self.offboard_reply = response
            await self.release_reply
        return response

    def wait_stationary_local_position(self):
        def ready_position():
            local = self.data.get("px4_local")
            return (local and local.xy_valid and local.z_valid and local.v_xy_valid and local.v_z_valid
                    and local.heading_good_for_control and self.mode(HOLD) and self.stationary())

        self.wait(ready_position, "PX4 did not report a valid stationary local position for priming")

    def revalidate_before_offboard_ack(self, *, require_retry=False):
        self.wait_stationary_local_position()
        initial = self.candidate(0.35, settle_ns=3 * SECOND_NS)
        since = len(self.events)
        self.start_priming()
        try:
            self.wait(lambda: self.offboard_reply is not None and self.mode(OFFBOARD),
                      "PX4 did not report Offboard with its accepted service reply held")
            observed = monotonic()
            self.wait(lambda: monotonic() - observed >= 0.12, "observe Offboard before releasing the reply")
            assert not self.confirm(OFFBOARD, since) and not self.setpoints
            revised = self.corridor((11, 11, 0))
            published = monotonic_ns()
            self.map.publish(revised)

            def bound_while_pending():
                return self.mode(OFFBOARD) and any(
                    event["outcome"] == "map_revalidated" and event["request_id"] == str(revised.revision)
                    for event, _ in self.events[since:]
                )

            self.wait(bound_while_pending, "renewed revision was not bound with the Offboard reply held", timeout=2)
            assert not self.confirm(OFFBOARD, since) and not self.setpoints, "setpoints preceded mode acknowledgement"
            print(f"PENDING_OFFBOARD_MAP: revision={revised.revision} "
                  f"publish_to_binding_ms={(monotonic_ns() - published) / 1e6:.2f}", flush=True)
            if require_retry:
                self.wait(lambda: self.offboard_attempts == 2 and self.confirm(OFFBOARD, since) and self.setpoints,
                          "retry did not confirm Offboard while the first reply was still held", timeout=4)
                assert any(event["outcome"] == "retried" for event, _ in self.events[since:])
                print("PASS: one Offboard retry obtained a paired reply while the first reply was held", flush=True)
        finally:
            self.release_reply.set_result(None)

        self.wait(lambda: self.confirm(OFFBOARD, since) and self.setpoints,
                  "mode acknowledgement did not release setpoints")
        self.wait(lambda: self.data["odometry"].pose.pose.position.x - initial[0] > 0.18,
                  "PX4 did not move on the rebound trajectory")
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        self.withdraw()
        self.wait(lambda: self.confirmed_hold(since_event, since_ack), "PX4 did not confirm Hold after withdrawal")
        print("PASS: pending Offboard bound a new revision and waited for acknowledgment before movement", flush=True)

    def verify_offboard_ack_timeout(self):
        self.wait_stationary_local_position()
        self.hold_all_offboard_replies = True
        self.candidate(0.35, settle_ns=3 * SECOND_NS)
        since = len(self.events)
        since_modes = len(self.mode_changes)
        since_ack = len(self.acknowledgements)
        self.start_priming()
        try:
            self.wait(lambda: self.offboard_reply is not None and self.mode(OFFBOARD),
                      "PX4 did not report Offboard with the first accepted reply held")
            self.wait(lambda: any(
                event["outcome"] == "timeout" and event["requested_mode"] == str(OFFBOARD)
                and "service acknowledgement" in detail for event, detail in self.events[since:]
            ), "adapter did not time out waiting for the Offboard service replies")
            assert self.offboard_attempts == 2, self.offboard_attempts
            assert not self.confirm(OFFBOARD, since) and not self.setpoints, "motion escaped acknowledgement gating"

            def recovered_mode():
                if self.confirmed_hold(since, since_ack):
                    return "Hold"
                if any(mode in LANDING_MODES for _, mode, _ in self.mode_changes[since_modes:]):
                    return "autonomous recovery"
                return None

            recovery = self.wait(recovered_mode, "PX4 did not reach Hold or autonomous recovery after Offboard timeout")
            assert not self.setpoints, "motion escaped acknowledgement gating during recovery"
            print(f"PASS: both Offboard replies timed out and PX4 reached {recovery} with zero trajectory setpoints",
                  flush=True)
        finally:
            self.release_reply.set_result(None)


class LiveExplorationFixture(Fixture):
    def __init__(self, node, gcs):
        super().__init__(node, gcs)
        self.recent_faults = deque(maxlen=6)
        self.mission_changes = deque(maxlen=6)
        self.obstacle_faults = []
        self.spawning_obstacle = False
        self.verified_scope = None
        self.verified_revisions = set()
        self.begin = node.create_client(Trigger, BASE + "exploration/start")
        self.pause_exploration = node.create_client(Trigger, BASE + "exploration/pause")
        self.feedback = node.create_publisher(ExplorationFeedback, BASE + "exploration/feedback", 5)
        node.create_subscription(OccupancyGrid3D, "/forestpilot/mapping/occupancy", self.record_live_map,
                                 RETAINED, raw=True)
        for kind, topic, name in (
            (ExplorationTarget, BASE + "exploration/target", "goal"),
            (TrajectoryCandidate, BASE + "planning/candidate", "candidate"),
            (NavigationStatus, BASE + "planning/status", "planner_status"),
        ):
            node.create_subscription(kind, topic, lambda msg, key=name: self.data.update({key: msg}), RETAINED)
        node.create_subscription(MissionStatus, BASE + "exploration/status", self.record_mission, RETAINED)
        node.create_subscription(SafetyEvent, BASE + "safety/events", self.record_fault, 5)

    def record_live_map(self, data):
        received_at = monotonic_ns()
        self.data["live_map"] = occupancy_message(data)
        self.live_map_at = received_at

    def record_mission(self, message):
        previous = self.data.get("mission")
        if previous is None or (message.state, message.target_id) != (previous.state, previous.target_id):
            self.mission_changes.append((message.state, message.target_id, message.detail))
        self.data["mission"] = message

    def record_fault(self, event):
        if event.unhealthy_inputs:
            self.recent_faults.append(event.detail)
            if self.spawning_obstacle:
                self.obstacle_faults.append(event.detail)

    def approved_goal(self, after_stamp):
        live, goal, candidate, status, lease = (
            self.data.get(key) for key in ("live_map", "goal", "candidate", "planner_status", "permission")
        )
        now = stamp_ns(self.header().stamp)
        if (all((live, goal, candidate, status, lease)) and goal.target_id and candidate.points
                and status.state == NavigationStatus.CANDIDATE_READY
                and dist(xyz(candidate.points[-1].pose.position), xyz(goal.goal.pose.position)) < 0.01
                and self.heading_error(self.yaw(candidate.points[-1].pose.orientation),
                                       self.yaw(goal.goal.pose.orientation)) < 0.01
                and candidate.trajectory_id == status.trajectory_id == lease.trajectory_id
                and live.revision == goal.map_revision == status.map_revision == lease.map_revision
                and lease.granted and after_stamp < stamp_ns(lease.header.stamp) <= now
                and now + 20_000_000 < stamp_ns(lease.expires_at)):
            scope = goal.target_id, candidate.trajectory_id
            if scope != self.verified_scope:
                self.verified_scope = scope
                self.verified_revisions.clear()
            self.verified_revisions.add(lease.map_revision)
            if len(self.verified_revisions) >= 2:
                return goal, candidate, lease
        return None

    @staticmethod
    def yaw(q):
        return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    @staticmethod
    def heading_error(current, desired):
        error = current - desired
        return abs(atan2(sin(error), cos(error)))

    def measure_exploration(self):
        started_sim_ns = stamp_ns(self.header().stamp)
        started_wall_ns = monotonic_ns()
        try:
            self.explore()
        finally:
            wall_ns = monotonic_ns() - started_wall_ns
            sim_ns = stamp_ns(self.header().stamp) - started_sim_ns
            timing = {"wall_sec": round(wall_ns / SECOND_NS, 3), "sim_sec": round(sim_ns / SECOND_NS, 3),
                      "real_time_factor": round(sim_ns / wall_ns, 3)}
            print(f"LIVE_EXPLORE_TIMING: {json.dumps(timing)}", flush=True)

    def explore(self, *, block_with_obstacle=False):
        live = self.wait(lambda: self.data.get("live_map"), "live mapper did not publish occupancy")
        assert live.voxel_count, "empty live map"
        started = self.call(self.begin, Trigger.Request())
        assert started.success, started.message
        last_attempt = 0
        since, before = len(self.events), len(self.setpoints)
        for _ in range(5):
            try:
                goal, candidate, lease = self.wait(
                    lambda: self.approved_goal(last_attempt), "no live frontier stayed authorized across two revisions",
                    timeout=30,
                )
            except RuntimeError:
                for key in ("goal", "mission", "planner_status"):
                    print(f"LIVE_EXPLORE {key}: {self.data.get(key)}", flush=True)
                raise
            last_attempt = stamp_ns(lease.header.stamp)
            self.identity = candidate.trajectory_id
            response = self.call(self.start, Trigger.Request())
            print(f"LIVE_EXPLORE: map={lease.map_revision} target={goal.target_id} trajectory={self.identity} "
                  f"start={response.message}", flush=True)
            if response.success:
                break
            assert response.message == "no fresh permission matches a trajectory", response.message
        else:
            raise RuntimeError("five live Offboard requests arrived between positive leases")
        initial = xyz(self.data["odometry"].pose.pose.position)
        target = xyz(goal.goal.pose.position)
        target_yaw = self.yaw(goal.goal.pose.orientation)
        goal_distance = dist(initial, target)
        assert 0.12 <= goal_distance <= 0.65, f"unexpected first exploration leg: {goal_distance:.3f} m"
        print(f"LIVE_EXPLORE: required displacement={goal_distance:.3f} m, "
              f"plan duration={stamp_ns(candidate.points[-1].time_from_start) / SECOND_NS:.2f} s", flush=True)

        def verify_motion_allowed():
            if self.inhibited_at is not None:
                moved = dist(initial, xyz(self.data["odometry"].pose.pose.position))
                raise RuntimeError(f"PX4 motion was inhibited after displacement of {moved:.3f} m. "
                                   f"Mission transitions: {list(self.mission_changes)}. "
                                   f"Recent safety faults: {list(self.recent_faults)}")

        last_feedback = None

        def acknowledge(state):
            nonlocal last_feedback
            current = self.data.get("goal")
            mission = self.data.get("mission")
            if mission and state == ExplorationFeedback.STARTED and mission.state == MissionStatus.NAVIGATING:
                return mission.target_id == goal.target_id
            if mission and state == ExplorationFeedback.REACHED and mission.detail == "observation pose reached":
                return True
            reached_sent = last_feedback is not None and last_feedback[0][1] == ExplorationFeedback.REACHED
            if self.inhibited_at is not None and state == ExplorationFeedback.REACHED and reached_sent:
                # Goal withdrawal can reach the adapter before this subscriber sees the mission status.
                return False
            verify_motion_allowed()
            in_navigation_mode = self.mode(OFFBOARD) or (state == ExplorationFeedback.STARTED and self.mode(HOLD))
            if current and current.target_id == goal.target_id and in_navigation_mode:
                scope = current.map_revision, state
                now = monotonic()
                if last_feedback is None or scope != last_feedback[0] or now - last_feedback[1] >= 0.1:
                    self.feedback.publish(ExplorationFeedback(
                        header=self.header(), target_id=current.target_id, map_revision=current.map_revision, state=state,
                    ))
                    last_feedback = scope, now
            return False

        self.wait(lambda: acknowledge(ExplorationFeedback.STARTED), "explorer did not acknowledge active navigation")

        def entered_offboard():
            verify_motion_allowed()
            return self.mode(OFFBOARD) and self.confirm(OFFBOARD, since) and len(self.setpoints) > before

        self.wait(entered_offboard, "PX4 did not enter confirmed Offboard on the live map")
        print("LIVE_EXPLORE: PX4 confirmed Offboard and the adapter emitted trajectory setpoints", flush=True)
        if block_with_obstacle:
            self.check_sensed_obstacle(candidate, before)
            return

        def pose_errors():
            pose = self.data["odometry"].pose.pose
            position = xyz(pose.position)
            heading_error = self.heading_error(self.yaw(pose.orientation), target_yaw)
            return dist(initial, position), dist(position, target), heading_error

        def arrival():
            verify_motion_allowed()
            moved, position_error, heading_error = pose_errors()
            return (self.mode(OFFBOARD) and moved >= 0.6 * goal_distance
                    and position_error <= 0.10 and heading_error <= 0.20)

        try:
            self.wait(arrival, "PX4 did not move to the selected observation pose and heading", timeout=45)
        except RuntimeError:
            _, position_error, heading_error = pose_errors()
            print(f"LIVE_EXPLORE: position error={position_error:.3f} m, heading error={heading_error:.3f} rad", flush=True)
            raise
        moved, final_error, heading_error = pose_errors()
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        try:
            self.wait(lambda: acknowledge(ExplorationFeedback.REACHED), "explorer did not acknowledge measured arrival")
        except RuntimeError:
            verify_motion_allowed()
            raise
        print(f"PASS: live map selected a frontier, PX4 moved {moved:.3f} m and the explorer recorded arrival "
              f"(position error={final_error:.3f} m, heading error={heading_error:.3f} rad)", flush=True)
        paused = self.call(self.pause_exploration, Trigger.Request())
        assert paused.success, paused.message
        self.wait(lambda: self.confirmed_hold(since_event, since_ack),
                  "withdrawing the exploration goal did not cause confirmed Hold")
        print("PASS: pausing exploration led to acknowledged PX4 Hold", flush=True)

    def check_sensed_obstacle(self, candidate, before):
        from ros_gz_interfaces.srv import SpawnEntity

        service = self.node.create_client(SpawnEntity, "/world/forest_warehouse/create")
        observed_grants = set()
        self.node.create_subscription(
            NavigationPermission, BASE + "safety/navigation_permission",
            lambda msg: observed_grants.add((msg.trajectory_id, msg.map_revision)) if msg.granted else None, 5,
        )
        self.wait(lambda: service.service_is_ready() and len(self.setpoints) >= before + 5,
                  "Gazebo did not offer spawning while the active leg was emitting setpoints")
        assert self.mode(OFFBOARD) and self.inhibited_at is None, "the route ended before injecting an obstacle"
        baseline = OccupancySnapshot(self.data["live_map"])
        points = tuple(xyz(point.pose.position) for point in candidate.points)
        current = xyz(self.data["odometry"].pose.pose.position)
        padding = vehicle_padding((0.66, 0.66, 0.72), 0.10, 0.05)
        clear = swept_clearance(baseline, points, padding, 200_000)
        assert clear.code == CheckClearance.Response.CLEAR, clear.detail

        size = (0.18, 0.18, 0.48)
        x, y, z = points[-1]
        for dx, dy in ((0.66, 0), (-0.66, 0), (0, 0.66), (0, -0.66)):
            center = x + dx, y + dy, z + 0.28
            if any(hypot(a - center[0], b - center[1]) < 0.62 for a, b, _ in (*points, current)):
                continue
            lower = baseline.grid_point(tuple(axis - span / 2 for axis, span in zip(center, size)))
            upper = baseline.grid_point(tuple(axis + span / 2 for axis, span in zip(center, size)))
            cells = set()
            for cell in product(*(range(floor(lo), floor(hi) + 1) for lo, hi in zip(lower, upper))):
                if baseline.cell_state(cell) != CellState.FREE:
                    continue
                corner = baseline.center(cell)
                half = baseline.resolution / 2 + padding
                lo, hi = tuple(axis - half for axis in corner), tuple(axis + half for axis in corner)
                if any(intersects_box(a, b, lo, hi) for a, b in zip(points, points[1:])):
                    cells.add(cell)
            if cells:
                break
        else:
            raise RuntimeError("no observed part of the swept envelope could safely fit the Gazebo obstacle")

        request = SpawnEntity.Request()
        request.entity_factory.pose.position = Point(x=center[0], y=center[1], z=center[2])
        request.entity_factory.pose.orientation.w = 1.0
        box = " ".join(str(axis) for axis in size)
        geometry = f"<geometry><box><size>{box}</size></box></geometry>"
        request.entity_factory.sdf = (
            '<sdf version="1.9"><model name="forestpilot_test_obstacle"><static>true</static><link name="box">'
            f'<visual name="visual">{geometry}</visual><collision name="collision">{geometry}</collision>'
            "</link></model></sdf>"
        )
        since_event, since_ack = len(self.events), len(self.acknowledgements)
        self.spawning_obstacle = True
        spawned_at = monotonic_ns()
        assert self.call(service, request).success, "Gazebo refused to spawn the obstacle"
        spawn_ack_at = monotonic_ns()
        print(f"LIVE_OBSTACLE: Gazebo inserted a box at {center}, initial map={baseline.revision}", flush=True)
        revision_seen = baseline.revision
        maps_seen = 0

        def sensed_box():
            nonlocal revision_seen, maps_seen
            raw = self.data["live_map"]
            if raw.revision <= revision_seen:
                return None
            revision_seen = raw.revision
            maps_seen += 1
            updated = OccupancySnapshot(raw)
            hit = {cell for cell in cells if updated.cell_state(cell) == CellState.OCCUPIED}
            result = swept_clearance(updated, points, padding, 200_000)
            if hit and result.code == CheckClearance.Response.OCCUPIED:
                return raw.revision, hit, self.live_map_at
            return None

        def elapsed_ms(start, end):
            return round((end - start) / 1e6, 2) if start is not None and end is not None else None

        detected_at = hold_at = None
        try:
            detected_revision, detected_cells, detected_at = self.wait(
                sensed_box, "live sensors did not map the obstacle inside the sweep",
            )
            self.wait(lambda: any(f"occupied voxel {cell}" in detail for cell in detected_cells
                                  for detail in self.obstacle_faults),
                      "the safety supervisor did not reject an occupied obstacle voxel")
            self.wait(lambda: self.confirmed_hold(since_event, since_ack),
                      "the detected obstacle did not lead to acknowledged PX4 Hold")
            hold_at = monotonic_ns()
            assert (candidate.trajectory_id, detected_revision) not in observed_grants
            self.report_timing(spawned_at)
        finally:
            timings = {
                "maps_seen": maps_seen,
                "spawn_to_ack_ms": elapsed_ms(spawned_at, spawn_ack_at),
                "spawn_to_occupied_map_ms": elapsed_ms(spawned_at, detected_at),
                "occupied_map_to_inhibited_ms": elapsed_ms(detected_at, self.inhibited_at),
                "spawn_to_inhibited_ms": elapsed_ms(spawned_at, self.inhibited_at),
                "inhibited_to_hold_ms": elapsed_ms(self.inhibited_at, hold_at),
            }
            print("OBSTACLE_TIMING: " + json.dumps(timings), flush=True)
        print(f"PASS: live map {detected_revision} marked {sorted(detected_cells)} occupied and PX4 confirmed Hold",
              flush=True)


class LiveEnvelopeFixture(FollowFixture):
    SECTORS = (("front", "rear"), ("left", "right"), ("above", "below"))

    def __init__(self, node, gcs):
        super().__init__(node, gcs, scope=BASE)
        node.create_subscription(OccupancyGrid3D, "/forestpilot/mapping/occupancy",
                                 lambda msg: self.data.update(live_map=msg), RETAINED)
        node.create_subscription(DiagnosticArray, "/forestpilot/mapping/diagnostics", self.record_mapping, 5)
        node.create_subscription(DiagnosticArray, BASE + "follow/diagnostics",
                                 lambda msg: self.data.update(follow_diagnostic=msg), RETAINED)
        node.create_subscription(NavigationStatus, BASE + "planning/status",
                                 lambda msg: self.data.update(planner_status=msg), RETAINED)
        if os.environ.get("FORESTPILOT_MAPPING_LIDAR") == "1":
            node.create_subscription(PointCloud2, "/forestpilot/input/lidar/points",
                                     lambda msg: self.data.update(live_lidar=msg), qos_profile_sensor_data)
        self.granted = set()
        self.last_track_observation = 0
        self.goal_received = {}
        self.candidate_received = {}
        node.create_subscription(NavigationPermission, BASE + "safety/navigation_permission", self.record_grant, 5)

    def track_header(self):
        """Timestamp each simulated target observation with its acquired pose."""
        odometry = self.data.get("odometry")
        if odometry is None:
            return None
        stamp = stamp_ns(odometry.header.stamp)
        if not self.last_track_observation < stamp <= stamp_ns(self.header().stamp):
            return None
        self.last_track_observation = stamp
        return odometry.header

    def record_grant(self, lease):
        if lease.granted:
            self.granted.add((lease.trajectory_id, lease.map_revision))

    def record_goal(self, goal):
        super().record_goal(goal)
        if goal.target_id:
            self.goal_received.setdefault(goal.map_revision, monotonic_ns())

    def record_candidate(self, message):
        super().record_candidate(message)
        if message.trajectory_id:
            self.candidate_received.setdefault(message.map_revision, monotonic_ns())

    def record_mapping(self, message):
        if message.status:
            values = {item.key: item.value for item in message.status[0].values}
            self.data["map_metrics"] = (int(values["revision"]), values)

    def count_hover(self, snapshot, pose, radius, sectors):
        """Tally padded hover cells by heading and their dominant displacement."""
        origin = xyz(pose.position)
        start = snapshot.grid_point(origin)
        radius /= snapshot.resolution
        indices = (range(floor(axis - radius), floor(axis + radius) + 1) for axis in start)
        q = pose.orientation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = cos(yaw), sin(yaw)
        counts = Counter()
        for index in product(*indices):
            state = snapshot.cell_state(index).name
            counts[state] += 1
            dx, dy, dz = (center - position for center, position in zip(snapshot.center(index), origin))
            offsets = (c * dx + s * dy, -s * dx + c * dy, dz)
            axis = max(range(3), key=lambda direction: abs(offsets[direction]))
            positive, negative = self.SECTORS[axis]
            sectors[negative if offsets[axis] < 0 else positive][state] += 1
        return counts

    def check_live_envelope(self):
        self.target_origin = xyz(self.data["odometry"].pose.pose.position)
        self.motion_started = stamp_ns(self.header().stamp) - 2 * SECOND_NS
        padding = vehicle_padding((0.66, 0.66, 0.72), 0.10, 0.05)
        classifications = Counter()
        sources = Counter()
        hover_counts = []
        hover_offsets = []
        sectors = {name: Counter() for pair in self.SECTORS for name in pair}
        rear_returns = []
        close_down_returns = []
        ray_timings = []
        gates = {"follow": Counter(), "planner": Counter(), "safety": Counter()}
        sampled_revisions = set()
        latest = 0
        since_mode = len(self.mode_changes)

        def fresh_map():
            message = self.data.get("live_map")
            metrics_revision, metrics = self.data.get("map_metrics", (0, {}))
            if (message and message.voxels and message.revision > latest
                    and message.revision == metrics_revision
                    and 0 <= stamp_ns(self.header().stamp) - stamp_ns(message.header.stamp) <= 500_000_000):
                return message, metrics
            return None

        for _ in range(12):
            message, metrics = self.wait(fresh_map, "did not receive a new airborne map with diagnostics", timeout=8)
            latest = message.revision
            sampled_revisions.add(latest)
            depth = int(metrics.get("depth_clouds", "1"))
            lidar = int(metrics.get("lidar_clouds", "0"))
            sources.update(depth=depth, lidar=lidar, fused=bool(depth and lidar))
            ray_timings.append(float(metrics["ray_update_ms"]))
            follow = self.data.get("follow_diagnostic")
            planner = self.data.get("planner_status")
            permission = self.data.get("permission")
            gates["follow"][follow.status[0].message if follow and follow.status else "no report"] += 1
            gates["planner"][planner.detail if planner else "no report"] += 1
            gates["safety"][permission.detail if permission else "no report"] += 1
            snapshot = OccupancySnapshot(message)
            pose = self.data["odometry"].pose.pose
            origin = xyz(pose.position)
            hover_offsets.append(hypot(origin[0], origin[1]))
            destination = (origin[0] + 0.30, origin[1], origin[2])
            result = swept_clearance(snapshot, (origin, destination), padding, 200_000)
            classifications[result.code] += 1
            counts = self.count_hover(snapshot, pose, padding, sectors)
            hover_counts.append((counts["FREE"], sum(counts.values()), counts["UNKNOWN"]))
            scan = self.data.get("live_lidar")
            if scan is not None and 0 <= stamp_ns(self.header().stamp) - stamp_ns(scan.header.stamp) <= 500_000_000:
                assert scan.header.frame_id == "lidar_link", "LiDAR cloud has an unexpected acquisition frame"
                points = filter_xyz(read_xyz(scan), 0.2, 20.0, stride=1)
                rear_returns.append(int((points[:, 0] < 0).sum()))
                close_down = (points[:, 2] < 0) & ((points * points).sum(axis=1) < 0.65**2)
                close_down_returns.append(int(close_down.sum()))

        summary = ", ".join(f"{name.lower()}={classifications[code]}" for name, code in (
            ("CLEAR", CheckClearance.Response.CLEAR), ("OCCUPIED", CheckClearance.Response.OCCUPIED),
            ("UNKNOWN", CheckClearance.Response.UNKNOWN), ("OUT_OF_BOUNDS", CheckClearance.Response.OUT_OF_BOUNDS),
            ("INVALID", CheckClearance.Response.INVALID_CANDIDATE),
        ))
        print(f"LIVE_ENVELOPE: scenario={os.environ['FOREST_SCENARIO']} revisions=12 "
              f"latest_observed_voxels={snapshot.observed_count} {summary}", flush=True)
        print(f"LIVE_HOVER: observed_free={min(row[0] for row in hover_counts)}..{max(row[0] for row in hover_counts)} "
              f"total_voxels={min(row[1] for row in hover_counts)}..{max(row[1] for row in hover_counts)} "
              f"unknown={min(row[2] for row in hover_counts)}..{max(row[2] for row in hover_counts)}", flush=True)
        for name, counts in sectors.items():
            print(f"LIVE_SECTOR: {name} free={counts['FREE']} occupied={counts['OCCUPIED']} "
                  f"unknown={counts['UNKNOWN']} out_of_bounds={counts['OUT_OF_BOUNDS']} total={sum(counts.values())}",
                  flush=True)
        print(f"LIVE_SOURCES: depth={sources['depth']} lidar={sources['lidar']} fused={sources['fused']} "
              f"ray_update_ms_median={median(ray_timings):.3f} max={max(ray_timings):.3f}", flush=True)
        if os.environ.get("FORESTPILOT_MAPPING_LIDAR") == "1":
            assert sources["depth"] and sources["lidar"] and sources["fused"], "live sensor fusion did not occur"
            scan_profile = os.environ.get("FORESTPILOT_LIDAR_SCAN", "forward")
            assert rear_returns, "no live raw LiDAR scans received"
            max_rear = max(rear_returns)
            print(f"LIVE_SCAN: profile={scan_profile} max_rear_returns={max_rear} "
                  f"max_downward_returns_under_0.65m={max(close_down_returns)} "
                  f"max_hover_xy_from_origin_m={max(hover_offsets):.3f}", flush=True)
            assert bool(max_rear) == (scan_profile != "forward"), "rear returns do not match the scan profile"
        assert self.mode(HOLD) and all(mode == HOLD for _, mode, _ in self.mode_changes[since_mode:]) and not self.setpoints, (
            "the envelope probe must observe the stock PX4 Hold"
        )
        print(f"LIVE_PERMISSION: granted_trajectory_revisions={len(self.granted)} setpoints={len(self.setpoints)}", flush=True)
        matched_revisions = sampled_revisions & self.goal_received.keys() & self.candidate_received.keys()
        delays = [self.candidate_received[revision] - self.goal_received[revision] for revision in matched_revisions]
        delays_ms = [delay / 1e6 for delay in delays if delay >= 0]
        if delays_ms:
            print(f"LIVE_PLANNING: matched={len(delays_ms)} of 12 "
                  f"goal_to_candidate_ms_median={median(delays_ms):.3f} max={max(delays_ms):.3f}", flush=True)
        else:
            print("LIVE_PLANNING: matched=0 of 12", flush=True)
        for gate, counts in gates.items():
            for detail, samples in counts.most_common(3):
                print(f"LIVE_GATE: {gate} samples={samples} detail={detail}", flush=True)
        if not classifications[CheckClearance.Response.CLEAR]:
            assert not self.granted, "permission was granted with no observed free approach"
            print("PASS: blocked live envelopes withheld follow motion permission", flush=True)
        else:
            print("PASS: observed a live map with a clear approach envelope", flush=True)
        self.target_origin = None


def verify(fixture, offboard_pid, check):
    fixture.wait(lambda: all(name in fixture.data for name in ("clock", "px4", "odometry"))
                 and fixture.data["px4"].pre_flight_checks_pass, "SITL preflight checks did not pass", timeout=50)
    if fixture.data["px4"].arming_state != VehicleStatus.ARMING_STATE_DISARMED:
        raise RuntimeError("start the controlled check with a fresh, disarmed SITL instance")
    refused = fixture.call(fixture.start, Trigger.Request())
    assert not refused.success and not fixture.setpoints, refused
    fixture.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
    no_target = dict.fromkeys(("param4", "param5", "param6", "param7"), float("nan"))
    fixture.command(VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF, **no_target)
    min_altitude = 2.3 if check in ("live-explore", "live-obstacle") else 1.7
    dwell = 0.0
    if check in FOREST_CHECKS:
        min_altitude, dwell = 2.05, 0.6
    if check == "course-speed":
        dwell = 3.0
    held_since = None

    def settled_takeoff():
        nonlocal held_since
        if (fixture.mode(HOLD) and fixture.stationary()
                and min_altitude < fixture.data["odometry"].pose.pose.position.z < 4.0):
            now = monotonic()
            held_since = now if held_since is None else held_since
            return now - held_since >= dwell
        held_since = None
        return False

    fixture.wait(settled_takeoff, "SITL takeoff did not settle in Hold",
                 timeout=90 if check.startswith("live-") or check in FOREST_CHECKS else 45)
    battery = fixture.wait(lambda: fixture.data.get("battery"), "normalized battery telemetry is unavailable")
    assert battery.present and 0 <= battery.percentage <= 1, battery
    print(f"PASS: battery telemetry {battery.percentage:.0%}", flush=True)

    if check == "motion":
        initial = fixture.candidate(0.35)
        fixture.enter()
        fixture.wait(lambda: fixture.data["odometry"].pose.pose.position.x - initial[0] > 0.18,
                     "Gazebo did not report the expected eastward movement")
        moved = fixture.data["odometry"].pose.pose.position.x - initial[0]
        since_event, since_ack = len(fixture.events), len(fixture.acknowledgements)
        withdrawn_at = monotonic_ns()
        fixture.withdraw()
        fixture.wait(lambda: fixture.confirmed_hold(since_event, since_ack),
                     "revocation did not cause an acknowledged and confirmed Hold")
        print(f"PASS: Offboard movement {moved:.2f} m east, then safety revocation and confirmed Hold", flush=True)
        fixture.report_timing(withdrawn_at)
    elif check == "follow":
        fixture.follow()
    elif check == "handoff":
        fixture.handoff()
    elif check == "live-envelope":
        fixture.check_live_envelope()
    elif check in ("live-explore", "live-obstacle", *COURSE_CHECKS):
        try:
            if check in COURSE_CHECKS:
                fixture.fly_course(check)
            elif check == "live-explore":
                fixture.measure_exploration()
            else:
                fixture.explore(block_with_obstacle=True)
        except (RuntimeError, AssertionError) as error:
            if check not in COURSE_CHECKS and isinstance(error, AssertionError):
                raise
            course_offboard = check in COURSE_CHECKS and fixture.mode(OFFBOARD)
            if course_offboard:
                fixture.withdraw()

            def ready_for_landing():
                return fixture.data["px4"].nav_state in (HOLD, *LANDING_MODES)

            if course_offboard or fixture.inhibited_at is not None:
                fixture.wait(lambda: ready_for_landing()
                             or fixture.data["px4"].arming_state == VehicleStatus.ARMING_STATE_DISARMED,
                             "PX4 did not reach Hold, autonomous landing, or disarm after inhibition", timeout=120)
            if ready_for_landing():
                fixture.land(timeout=120, **no_target)
                if check in COURSE_CHECKS:
                    print("COURSE: landed and disarmed after an incomplete check", flush=True)
                else:
                    print("LIVE_EXPLORE: landed and disarmed after withholding motion", flush=True)
            raise
    elif check == "priming-map":
        fixture.revalidate_during_priming()
    elif check in ("pending-offboard-map", "lost-offboard-reply"):
        fixture.revalidate_before_offboard_ack(require_retry=check == "lost-offboard-reply")
    elif check == "offboard-ack-timeout":
        fixture.verify_offboard_ack_timeout()
    elif check == "pending-map":
        fixture.interrupt_handoff()
    elif check.startswith("planner-"):
        fixture.fly_planner_follow(revalidate=check != "planner-follow")
    else:
        fixture.candidate(0.0)
        fixture.enter()
        os.kill(offboard_pid, signal.SIGTERM)
        fixture.wait(lambda: fixture.data["px4"].nav_state != OFFBOARD,
                     "PX4 did not exit Offboard when the external control stream stopped")
        print(f"PASS: PX4 exited Offboard autonomously after control-link loss (mode {fixture.data['px4'].nav_state})", flush=True)

    fixture.land(timeout=120 if check.startswith("live-") else 60, **no_target)
    print("PASS: PX4 landed and disarmed", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("check", choices=["motion", "link-loss", "follow", "handoff", "planner-follow",
                                          "planner-revalidate", "pending-map", "priming-map", "live-envelope",
                                          "pending-offboard-map", "lost-offboard-reply", "offboard-ack-timeout",
                                          "live-explore", "live-obstacle",
                                          *COURSE_CHECKS])
    parser.add_argument("--offboard-pid", type=int, required=True)
    args = parser.parse_args()
    if args.offboard_pid <= 1 or os.environ.get("FORESTPILOT_SITL_OFFBOARD") != "1":
        raise ValueError("the control check needs its isolated SITL adapter process")
    if args.check in COURSE_CHECKS and os.environ.get("FOREST_SCENARIO") != scenario_for(args.check):
        raise ValueError("the prepared map requires the matching Gazebo flight course")
    rclpy.init()
    node = rclpy.create_node("sitl_control_probe")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as gcs:
            gcs.bind(("127.0.0.1", 14550))
            fixture = {**dict.fromkeys(COURSE_CHECKS, CourseFixture), "course-chain": CourseChainFixture,
                       "course-speed": SpeedFixture,
                       **dict.fromkeys(FOREST_CHECKS, ForestCourseFixture),
                       "follow": FollowFixture, "handoff": HandoffFixture, "planner-follow": PlannerFollowFixture,
                       "planner-revalidate": PlannerFollowFixture, "pending-map": PendingMapFixture,
                       "pending-offboard-map": PendingOffboardMapFixture,
                       "lost-offboard-reply": PendingOffboardMapFixture,
                       "offboard-ack-timeout": PendingOffboardMapFixture,
                       "live-envelope": LiveEnvelopeFixture, "live-explore": LiveExplorationFixture,
                       "live-obstacle": LiveExplorationFixture}.get(
                args.check, Fixture,
            )
            probe = fixture(node, gcs)
            try:
                verify(probe, args.offboard_pid, args.check)
            finally:
                probe.report_revalidation_timings()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
