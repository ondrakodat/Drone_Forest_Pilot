"""Exercise the safety supervisor with synthetic inputs or live disarmed SITL."""

import argparse
from itertools import product
from time import monotonic

from geometry_msgs.msg import Point, Pose, PoseWithCovariance
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import InputStatus, NavigationPermission, NavigationStatus, OccupancyGrid3D
from forestpilot_interfaces.msg import OccupancyVoxel, SafeResponseRequest, SafetyEvent, SafetyStatus
from forestpilot_interfaces.msg import TrajectoryCandidate, TrajectoryPoint, VehicleState

BASE = "/forestpilot/"
RETAINED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
INPUTS = ("imu", "depth", "localization")


class Fixture:
    def __init__(self, node):
        self.node = node
        self.now = 12 * SECOND_NS
        self.position = Point(x=2.5, y=3.5, z=3.5)
        self.revision = 100
        self.identity = 10
        self.planner = None
        self.mode = VehicleState.MODE_HOLD
        self.armed = True
        self.connected = True
        self.failsafe = False
        self.battery = None
        self.input_states = {name: InputStatus.VALID for name in INPUTS}
        self.clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        self.maps = node.create_publisher(OccupancyGrid3D, BASE + "mapping/occupancy", RETAINED)
        self.plans = node.create_publisher(TrajectoryCandidate, BASE + "planning/candidate", RETAINED)
        self.planner_status = node.create_publisher(NavigationStatus, BASE + "planning/status", RETAINED)
        self.odom = node.create_publisher(Odometry, BASE + "localization/odometry", qos_profile_sensor_data)
        self.power = node.create_publisher(BatteryState, BASE + "vehicle/battery", qos_profile_sensor_data)
        self.vehicles = node.create_publisher(VehicleState, BASE + "vehicle/state", 5)
        self.inputs = {name: node.create_publisher(InputStatus, BASE + "health/" + name, 5) for name in INPUTS}
        self.reset = node.create_client(Trigger, BASE + "safety/reset_emergency")
        self.data = {}
        self.events = []
        for kind, name in ((SafetyStatus, "status"), (NavigationPermission, "navigation_permission"),
                           (SafeResponseRequest, "safe_response")):
            node.create_subscription(kind, BASE + "safety/" + name,
                                     lambda message, key=name: self.data.update({key: message}), 5)
        node.create_subscription(SafetyEvent, BASE + "safety/events", self.events.append, 10)

    def header(self):
        return Header(frame_id="odom", stamp=Time(nanoseconds=self.now).to_msg())

    def tick(self):
        self.now += 30_000_000
        header = self.header()
        self.clock.publish(Clock(clock=header.stamp))
        for name, state in self.input_states.items():
            if state is not None:
                self.inputs[name].publish(InputStatus(
                    input_name=name, state=state, header=header, last_valid_stamp=header.stamp,
                ))
        self.odom.publish(Odometry(header=header, child_frame_id="base_link",
                                   pose=PoseWithCovariance(pose=Pose(position=self.position))))
        self.vehicles.publish(VehicleState(
            header=header, connected=self.connected, armed=self.armed, mode=self.mode, failsafe=self.failsafe,
        ))
        if self.planner is not None:
            identity, revision = self.planner
            self.planner_status.publish(NavigationStatus(
                header=header, state=NavigationStatus.CANDIDATE_READY, trajectory_id=identity, map_revision=revision,
            ))
        if self.battery is not None:
            self.power.publish(BatteryState(header=header, present=True, percentage=self.battery))

    def scene(self, *, unknown=False):
        self.revision += 1
        self.tick()
        message = OccupancyGrid3D(header=self.header(), revision=self.revision, resolution=1.0, size=(9, 8, 8))
        for cell in product(range(9), range(8), range(8)):
            if unknown and cell == (3, 3, 3):
                continue
            message.voxels.append(OccupancyVoxel(index=cell, state=OccupancyVoxel.FREE))
        self.maps.publish(message)

    def candidate(self, *, malformed=False, overspeed=False, future=False):
        self.tick()
        self.identity += 1
        self.planner = self.identity, self.revision
        header = self.header()
        if future:
            header.stamp = Time(nanoseconds=self.now + SECOND_NS).to_msg()
        first = TrajectoryPoint(pose=Pose(position=self.position))
        first.linear_velocity.x = 2.0 if overspeed else 0.0
        second = TrajectoryPoint(pose=Pose(position=Point(x=self.position.x + 0.3, y=3.5, z=3.5)))
        second.time_from_start.sec = 0 if malformed else 1
        self.plans.publish(TrajectoryCandidate(
            header=header, trajectory_id=self.identity, map_revision=self.revision,
            expires_at=Time(nanoseconds=self.now + 2 * SECOND_NS).to_msg(), points=[first, second],
        ))
        return self.identity

    def wait(self, predicate, label, *, feed=True):
        deadline = monotonic() + 6
        next_tick = 0.0
        while monotonic() < deadline:
            if feed and monotonic() >= next_tick:
                self.tick()
                next_tick = monotonic() + 0.03
            rclpy.spin_once(self.node, timeout_sec=0.015)
            value = predicate()
            if value:
                return value
        raise RuntimeError(f"{label}. Last state: {self.data}")

    def state(self, expected, fault="", *, granted=False):
        status = self.data.get("status")
        lease = self.data.get("navigation_permission")
        return (status and lease and status.header == lease.header and status.state == expected
                and fault in status.detail and lease.granted == granted)

    def expect(self, state, fault="", *, granted=False, feed=True):
        return self.wait(lambda: self.state(state, fault, granted=granted),
                         f"state {state} with {fault or 'no named fault'}, granted={granted}", feed=feed)

    def permit(self):
        self.expect(SafetyStatus.RECOVERY_PENDING)
        self.expect(SafetyStatus.NORMAL, granted=True)
        lease = self.data["navigation_permission"]
        assert lease.trajectory_id == self.identity and lease.map_revision == self.revision
        assert 0 < stamp_ns(lease.expires_at) - stamp_ns(lease.header.stamp) <= 200_000_000

    def response(self, code, *, old=0):
        def find():
            response = self.data.get("safe_response")
            return (response if response and response.response == code
                    and (code == SafeResponseRequest.NONE or response.request_id not in (0, old)) else None)

        message = self.wait(find, f"safe response code {code}")
        if message.request_id:
            assert stamp_ns(message.header.stamp) < stamp_ns(message.expires_at)
        return message

    def reset_response(self, success):
        assert self.reset.wait_for_service(timeout_sec=3)
        future = self.reset.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=3)
        assert future.done() and future.result().success == success, future.result()


def verify(fixture):
    fixture.expect(SafetyStatus.DEGRADED, "health report", feed=False)
    fixture.scene()
    fixture.candidate(malformed=True)
    fixture.expect(SafetyStatus.DEGRADED, "offsets must start")
    fixture.candidate(overspeed=True)
    fixture.expect(SafetyStatus.DEGRADED, "speed limit")
    fixture.candidate(future=True)
    fixture.expect(SafetyStatus.DEGRADED, "future-dated")
    fixture.scene(unknown=True)
    fixture.candidate()
    fixture.expect(SafetyStatus.DEGRADED, "stopping envelope rejected")
    fixture.scene()
    fixture.candidate()
    fixture.permit()
    fixture.scene()
    fixture.expect(SafetyStatus.DEGRADED, "map revision does not match")
    fixture.candidate()
    fixture.permit()
    print("PASS: fail-closed startup, timing and speed checks, unknown space, exact map and trajectory lease, recovery dwell")

    fixture.mode = VehicleState.MODE_OFFBOARD
    fixture.input_states["localization"] = InputStatus.INVALID
    fixture.expect(SafetyStatus.STOP_REQUESTED, "localization")
    fixture.response(SafeResponseRequest.HOLD)
    fixture.mode = VehicleState.MODE_HOLD
    fixture.expect(SafetyStatus.DEGRADED, "localization")
    fixture.response(SafeResponseRequest.NONE)
    fixture.input_states["localization"] = InputStatus.VALID
    fixture.scene()
    fixture.candidate()
    fixture.permit()
    fixture.input_states["depth"] = None
    fixture.candidate()
    fixture.expect(SafetyStatus.DEGRADED, "depth: health report missing or expired")
    fixture.input_states["depth"] = InputStatus.VALID
    fixture.scene()
    fixture.candidate()
    fixture.permit()
    fixture.expect(SafetyStatus.DEGRADED, "candidate is stale")
    fixture.scene()
    fixture.candidate()
    fixture.permit()
    fixture.candidate()
    fixture.planner = None
    fixture.expect(SafetyStatus.DEGRADED, "planner report missing or expired")
    print("PASS: invalid localization revokes motion, confirmed Hold clears the request, sensor and candidate age expire")

    fixture.scene()
    fixture.candidate()
    fixture.permit()
    fixture.mode = VehicleState.MODE_OFFBOARD
    fixture.connected = False
    fixture.expect(SafetyStatus.EMERGENCY, "link lost while last known armed")
    fixture.reset_response(False)
    fixture.connected = True
    fixture.mode = VehicleState.MODE_HOLD
    fixture.expect(SafetyStatus.EMERGENCY)
    fixture.reset_response(True)
    fixture.scene()
    fixture.candidate()
    fixture.permit()
    fixture.mode = VehicleState.MODE_OFFBOARD
    fixture.input_states["imu"] = InputStatus.INVALID
    fixture.expect(SafetyStatus.STOP_REQUESTED, "imu")
    hold = fixture.response(SafeResponseRequest.HOLD)
    fixture.expect(SafetyStatus.EMERGENCY, "response deadline")
    fixture.response(SafeResponseRequest.LAND, old=hold.request_id)
    fixture.mode = VehicleState.MODE_LAND
    fixture.expect(SafetyStatus.EMERGENCY)
    fixture.response(SafeResponseRequest.NONE)
    fixture.reset_response(True)
    fixture.mode = VehicleState.MODE_HOLD
    fixture.input_states["imu"] = InputStatus.VALID
    fixture.battery = 0.1
    fixture.scene()
    fixture.candidate()
    fixture.expect(SafetyStatus.DEGRADED, "battery is low")
    fixture.battery = 0.8
    fixture.candidate()
    fixture.permit()
    fixture.mode = VehicleState.MODE_OFFBOARD
    fixture.battery = 0.06
    fixture.expect(SafetyStatus.EMERGENCY, "critical battery")
    fixture.response(SafeResponseRequest.LAND)
    fixture.mode = VehicleState.MODE_LAND
    fixture.battery = 0.8
    fixture.expect(SafetyStatus.EMERGENCY)
    fixture.response(SafeResponseRequest.NONE)
    fixture.reset_response(True)
    fixture.mode = VehicleState.MODE_HOLD
    fixture.scene()
    fixture.candidate()
    fixture.permit()
    fixture.mode = VehicleState.MODE_OFFBOARD
    fixture.failsafe = True
    fixture.expect(SafetyStatus.EMERGENCY, "flight controller reported failsafe")
    fixture.reset_response(False)
    assert not fixture.data["safe_response"].request_id
    assert any(event.current_state == SafetyStatus.EMERGENCY for event in fixture.events)
    print("PASS: link loss, latched emergency reset, unconfirmed Hold escalates to Land, battery thresholds and PX4 failsafe")
    fixture.armed, fixture.failsafe = False, False
    fixture.mode = VehicleState.MODE_HOLD
    fixture.wait(
        lambda: fixture.state(SafetyStatus.EMERGENCY, "vehicle must be armed"),
        "fresh disarmed telemetry was not observed",
    )
    fixture.reset_response(True)
    fixture.expect(SafetyStatus.DEGRADED, "vehicle must be armed")
    fixture.clock.publish(Clock())
    fixture.expect(SafetyStatus.DEGRADED, "after a clock reset", feed=False)
    print("PASS: disarm permits operator reset and a ROS clock rewind discards the prior admission state")


def verify_without_clearance(fixture):
    fixture.expect(SafetyStatus.DEGRADED, "health report", feed=False)
    fixture.scene()
    fixture.candidate()
    fixture.expect(SafetyStatus.DEGRADED, "waiting for independent clearance")
    print("PASS: healthy inputs and a locally valid candidate cannot grant a lease without the independent service")


def verify_live(node, expect_connected):
    data = {}
    for kind, topic, key in ((SafetyStatus, "safety/status", "status"),
                             (NavigationPermission, "safety/navigation_permission", "permission"),
                             (VehicleState, "vehicle/state", "vehicle")):
        node.create_subscription(kind, BASE + topic, lambda msg, name=key: data.update({name: msg}), 5)
    deadline = monotonic() + 40
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.25)
        status, permission, vehicle = (data.get(key) for key in ("status", "permission", "vehicle"))
        if status is None or permission is None or vehicle is None or status.header != permission.header:
            continue
        communication_ok = "communication" not in status.unhealthy_inputs
        if (status.state == SafetyStatus.DEGRADED and not permission.granted and not vehicle.armed
                and vehicle.connected == expect_connected and communication_ok == expect_connected
                and (not expect_connected or status.inputs_healthy)):
            print(f"PASS: disarmed SITL, link {'connected' if expect_connected else 'expired'}, navigation inhibited")
            return
    raise RuntimeError(f"invalid disarmed SITL state: {data}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("check", choices=["fixture", "no-clearance", "connected", "disconnected"],
                        default="fixture", nargs="?")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("safety_probe")
    try:
        if args.check == "fixture":
            verify(Fixture(node))
        elif args.check == "no-clearance":
            verify_without_clearance(Fixture(node))
        else:
            verify_live(node, args.check == "connected")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
