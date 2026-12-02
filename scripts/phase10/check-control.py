"""Verify the isolated PX4 SITL command path with an observed synthetic corridor."""

import argparse
from itertools import product
from math import ceil, hypot
import os
import signal
import socket
from struct import pack
from time import monotonic, monotonic_ns

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleCommandAck, VehicleStatus
from px4_msgs.srv import VehicleCommand as CommandService
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import NavigationPermission, NavigationStatus, OccupancyGrid3D, OccupancyVoxel
from forestpilot_interfaces.msg import TrajectoryCandidate, TrajectoryPoint
from forestpilot_planning.local_motion import MotionLimits, Sample, rest_to_rest
from forestpilot_px4.telemetry import STATUS_TOPIC

BASE = "/forestpilot/verification/"
HOLD = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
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
        if values.get("outcome") == "inhibited":
            self.inhibited_at = monotonic_ns()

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
        mode = status.nav_state if status else None
        raise RuntimeError(f"{label}. PX4 mode={mode}, transitions={self.mode_changes[-12:]}, "
                           f"DDS acknowledgements={self.acknowledgements[-8:]}, "
                           f"permission={permission}, events={self.events[-12:]}")

    def call(self, service, request):
        if not service.wait_for_service(timeout_sec=8):
            raise RuntimeError(f"service {service.srv_name} is unavailable")
        future = service.call_async(request)
        return self.wait(lambda: future.result() if future.done() else None, service.srv_name)

    def command(self, code, **fields):
        result = self.call(self.px4, CommandService.Request(request=VehicleCommand(
            command=code, timestamp=stamp_ns(self.header().stamp) // 1000, target_system=1, target_component=1,
            source_system=1, source_component=190, from_external=True, **fields,
        ))).reply
        assert result.command == code and result.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, result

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

    def candidate(self, distance):
        self.revision += 1
        self.identity += 1
        header = self.header()
        occupancy = OccupancyGrid3D(header=header, revision=self.revision, resolution=0.5, size=(12, 12, 10),
                                    origin=Point(x=-2.5, y=-2.5, z=0.5))
        occupancy.voxels = [OccupancyVoxel(index=cell, state=OccupancyVoxel.FREE)
                            for cell in product(range(12), range(12), range(10))]
        self.map.publish(occupancy)
        pose = self.data["odometry"].pose.pose
        p, q = pose.position, pose.orientation
        location, rotation = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        zero = (0.0, 0.0, 0.0)
        first = Sample(0, location, rotation, zero, zero)
        # Leave time for PX4 to receive a continuous heartbeat and confirm the Offboard transition.
        hold = Sample(2_200_000_000, location, rotation, zero, zero)
        target = (location[0] + distance, location[1], location[2])
        motion = rest_to_rest(hold, target, rotation, MotionLimits(), slots=100)
        final = motion[-1]
        settle = Sample(final.elapsed_ns + 900_000_000, target, rotation, zero, zero)
        points = [TrajectoryPoint(
            time_from_start=Duration(nanoseconds=item.elapsed_ns).to_msg(),
            pose=Pose(position=Point(x=item.position[0], y=item.position[1], z=item.position[2]),
                      orientation=Quaternion(x=item.orientation[0], y=item.orientation[1],
                                             z=item.orientation[2], w=item.orientation[3])),
            linear_velocity=Vector3(x=item.velocity[0], y=item.velocity[1], z=item.velocity[2]),
            linear_acceleration=Vector3(x=item.acceleration[0], y=item.acceleration[1], z=item.acceleration[2]),
        ) for item in (first, hold, *motion, settle)]
        self.plan = TrajectoryCandidate(
            header=header, trajectory_id=self.identity, map_revision=self.revision, points=points,
            expires_at=Time(nanoseconds=stamp_ns(header.stamp) + settle.elapsed_ns + 500_000_000).to_msg(),
        )
        self.trajectory.publish(self.plan)
        self.wait(lambda: "permission" in self.data and self.data["permission"].granted
                  and self.data["permission"].trajectory_id == self.identity, "no safety lease")
        return location

    def enter(self):
        since, before = len(self.events), len(self.setpoints)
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
            last_attempt = self.wait(fresh_permission, "no current permission before the Offboard request", timeout=4)
            response = self.call(self.start, Trigger.Request())
            if response.success:
                break
            assert response.message == "no fresh permission matches a trajectory", response.message
        else:
            raise RuntimeError("five Offboard requests arrived between positive leases")
        self.wait(lambda: self.mode(OFFBOARD) and self.confirm(OFFBOARD, since)
                  and len(self.setpoints) > before, "PX4 did not enter confirmed Offboard and consume a setpoint")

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
    fixture.wait(lambda: fixture.mode(HOLD) and fixture.stationary()
                 and 1.7 < fixture.data["odometry"].pose.pose.position.z < 4.0, "SITL takeoff did not settle in Hold", timeout=45)
    battery = fixture.wait(lambda: fixture.data.get("battery"), "normalized battery telemetry is unavailable")
    assert battery.present and 0 <= battery.percentage <= 1, battery
    print(f"PASS: battery telemetry {battery.percentage:.0%}", flush=True)

    if check == "motion":
        initial = fixture.candidate(0.35)
        fixture.enter()
        fixture.wait(lambda: fixture.data["odometry"].pose.pose.position.x - initial[0] > 0.18,
                     "Gazebo did not report the expected eastward movement")
        moved = fixture.data["odometry"].pose.pose.position.x - initial[0]
        since = len(fixture.events)
        withdrawn_at = monotonic_ns()
        fixture.withdraw()
        fixture.wait(lambda: fixture.mode(HOLD) and fixture.confirm(HOLD, since),
                     "revocation did not cause an acknowledged and confirmed Hold")
        print(f"PASS: Offboard movement {moved:.2f} m east, then safety revocation and confirmed Hold", flush=True)
        fixture.report_timing(withdrawn_at)
    else:
        fixture.candidate(0.0)
        fixture.enter()
        os.kill(offboard_pid, signal.SIGTERM)
        fixture.wait(lambda: fixture.data["px4"].nav_state != OFFBOARD,
                     "PX4 did not exit Offboard when the external control stream stopped")
        print(f"PASS: PX4 exited Offboard autonomously after control-link loss (mode {fixture.data['px4'].nav_state})", flush=True)

    status = fixture.data["px4"]
    landing = (VehicleStatus.NAVIGATION_STATE_AUTO_LAND, VehicleStatus.NAVIGATION_STATE_AUTO_RTL)
    if status.arming_state == VehicleStatus.ARMING_STATE_ARMED and status.nav_state not in landing:
        fixture.command(VehicleCommand.VEHICLE_CMD_NAV_LAND, **no_target)
    fixture.wait(lambda: fixture.data["px4"].arming_state == VehicleStatus.ARMING_STATE_DISARMED,
                 "SITL did not land and disarm", timeout=60)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("check", choices=["motion", "link-loss"])
    parser.add_argument("--offboard-pid", type=int, required=True)
    args = parser.parse_args()
    if args.offboard_pid <= 1 or os.environ.get("FORESTPILOT_SITL_OFFBOARD") != "1":
        raise ValueError("the control check needs its isolated SITL adapter process")
    rclpy.init()
    node = rclpy.create_node("sitl_control_probe")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as gcs:
            gcs.bind(("127.0.0.1", 14550))
            verify(Fixture(node, gcs), args.offboard_pid, args.check)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
