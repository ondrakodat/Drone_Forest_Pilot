"""Verify ROS planning, candidate invalidation and independent clearance."""

from itertools import product
from math import hypot, sqrt
from time import monotonic

from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import (
    ExplorationTarget, InputStatus, NavigationStatus, OccupancyGrid3D, OccupancyVoxel, TrajectoryCandidate,
)
from forestpilot_interfaces.srv import CheckClearance

BASE = "/forestpilot/"
RETAINED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Fixture:
    def __init__(self, node):
        self.node = node
        self.now = 8 * SECOND_NS
        self.revision = 100
        self.target_id = 1
        self.variance = 0.0
        self.position = Point(x=2.5, y=5.15, z=2.5)
        self.body_speed = 0.4
        self.clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        self.maps = node.create_publisher(OccupancyGrid3D, BASE + "mapping/occupancy", RETAINED)
        self.targets = node.create_publisher(ExplorationTarget, BASE + "exploration/target", RETAINED)
        self.odometry = node.create_publisher(Odometry, BASE + "localization/odometry", qos_profile_sensor_data)
        self.health = node.create_publisher(InputStatus, BASE + "health/localization", 5)
        self.clearance = node.create_client(CheckClearance, BASE + "safety/check_clearance")
        self.data = {}
        for kind, name in ((Path, "global_path"), (TrajectoryCandidate, "candidate"), (NavigationStatus, "status")):
            node.create_subscription(kind, BASE + "planning/" + name,
                                     lambda msg, key=name: self.data.update({key: msg}), RETAINED)

    def tick(self):
        self.now += 30_000_000
        stamp = Time(nanoseconds=self.now).to_msg()
        self.clock.publish(Clock(clock=stamp))
        odometry = Odometry(child_frame_id="base_link")
        odometry.header.stamp = stamp
        odometry.header.frame_id = "odom"
        odometry.pose.pose.position = self.position
        odometry.pose.pose.orientation.z = odometry.pose.pose.orientation.w = sqrt(0.5)
        odometry.pose.covariance[0] = self.variance
        odometry.twist.twist.linear.x = self.body_speed
        self.odometry.publish(odometry)
        report = InputStatus(
            header=odometry.header, input_name="localization", state=InputStatus.VALID, last_valid_stamp=stamp,
        )
        self.health.publish(report)
        target = ExplorationTarget(target_id=self.target_id, map_revision=self.revision)
        target.goal.header = odometry.header
        target.goal.pose.position = Point(x=9.5, y=5.5, z=2.5)
        self.targets.publish(target)
        return odometry.header

    def scene(self, wall):
        self.revision += 1
        message = OccupancyGrid3D(header=self.tick(), resolution=1.0, size=(13, 11, 9), revision=self.revision)
        for x, y, z in product(range(13), range(11), range(9)):
            if x == 5 and wall == "unknown":
                continue
            blocked = x == 5 and wall == "gap" and not 3 <= z <= 6
            if wall == "stopping obstacle":
                blocked = (x, y, z) == (2, 6, 2)
            message.voxels.append(OccupancyVoxel(
                index=(x, y, z), state=OccupancyVoxel.OCCUPIED if blocked else OccupancyVoxel.FREE,
            ))
        self.maps.publish(message)

    def wait(self, condition, label, *, feed=True):
        deadline = monotonic() + 6
        next_tick = 0.0
        while monotonic() < deadline:
            if feed and monotonic() >= next_tick:
                self.tick()
                next_tick = monotonic() + 0.04
            rclpy.spin_once(self.node, timeout_sec=0.02)
            result = condition()
            if result:
                return result
        raise RuntimeError(f"{label}. Last status: {self.data.get('status')}")

    def ready(self):
        status, candidate, path = (self.data.get(key) for key in ("status", "candidate", "global_path"))
        if (status and candidate and path and status.state == NavigationStatus.CANDIDATE_READY
                and status.trajectory_id == candidate.trajectory_id and candidate.map_revision == self.revision
                and status.header == candidate.header == path.header):
            return candidate, path
        return None

    def cleared(self, state, detail):
        status, candidate, path = (self.data.get(key) for key in ("status", "candidate", "global_path"))
        return (status and candidate and path and status.state == state and detail in status.detail
                and not candidate.trajectory_id and not candidate.points and not path.poses
                and status.map_revision == candidate.map_revision and candidate.header == path.header)

    def independent_check(self, candidate):
        assert self.clearance.wait_for_service(timeout_sec=5)
        future = self.clearance.call_async(CheckClearance.Request(candidate=candidate))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
        assert future.done()
        result = future.result()
        assert result.result == CheckClearance.Response.CLEAR, result
        assert result.map_revision == candidate.map_revision and result.trajectory_id == candidate.trajectory_id


def verify(fixture):
    ready = NavigationStatus.CANDIDATE_READY
    rejected = NavigationStatus.REJECTED
    inactive = NavigationStatus.INACTIVE
    fixture.wait(lambda: fixture.cleared(inactive, "waiting"), "planner did not initialize", feed=False)
    fixture.scene("gap")
    candidate, path = fixture.wait(fixture.ready, "planner did not find the 3D detour")
    fixture.independent_check(candidate)
    assert len(path.poses) > 2 and max(p.pose.position.z for p in path.poses) > 3.5
    assert candidate.points[0].pose.position == fixture.position
    assert abs(candidate.points[0].linear_velocity.y - fixture.body_speed) < 1e-8
    offsets = [stamp_ns(point.time_from_start) for point in candidate.points]
    assert offsets[0] == 0 and all(a < b for a, b in zip(offsets, offsets[1:]))
    assert stamp_ns(candidate.header.stamp) + offsets[-1] < stamp_ns(candidate.expires_at)
    for point in candidate.points:
        v, a = point.linear_velocity, point.linear_acceleration
        assert hypot(v.x, v.y, v.z) <= 1.0 + 1e-8 and hypot(a.x, a.y, a.z) <= 0.8 + 1e-8
    assert candidate.points[-1].linear_velocity.x == candidate.points[-1].linear_velocity.y == 0.0
    print("PASS: A* detour, rotated odometry twist, ordered time samples, motion limits, independent clearance")

    fixture.scene("unknown")
    fixture.wait(lambda: fixture.cleared(rejected, "no observed free route"), "candidate survived an unknown wall")
    fixture.scene("stopping obstacle")
    fixture.wait(lambda: fixture.cleared(rejected, "stopping segment rejected"), "occupied stopping corridor was accepted")
    fixture.scene("open")
    old, _ = fixture.wait(fixture.ready, "open revision did not restore planning")
    fixture.position = Point(x=3.0, y=5.5, z=2.5)
    def replanned():
        result = fixture.ready()
        if result and result[0].trajectory_id != old.trajectory_id and result[0].points[0].pose.position == fixture.position:
            return result
        return None

    moved, _ = fixture.wait(replanned, "fresh odometry did not generate a new plan")
    assert moved.map_revision == old.map_revision
    fixture.variance = 1.0
    fixture.wait(lambda: fixture.cleared(rejected, "uncertainty"), "uncertain localization did not revoke the plan")
    fixture.variance = 0.0
    fixture.scene("open")
    fixture.wait(fixture.ready, "planning did not recover from uncertain localization")
    print("PASS: unknown and occupied cells revoke candidates, current odometry triggers replanning")

    fixture.wait(lambda: fixture.cleared(rejected, "stale"), "stalled inputs left a candidate latched", feed=False)
    fixture.scene("open")
    fixture.wait(fixture.ready, "fresh inputs did not restore planning")
    fixture.clock.publish(Clock())
    fixture.wait(lambda: fixture.data.get("status") and fixture.data["status"].state != ready
                 and not fixture.data["candidate"].trajectory_id, "clock rewind left a candidate latched", feed=False)
    fixture.now = SECOND_NS
    fixture.scene("open")
    fixture.wait(fixture.ready, "planner did not recover in the new ROS clock epoch")
    fixture.target_id = 0
    fixture.wait(lambda: fixture.cleared(inactive, "waiting"), "target cancellation left a candidate latched")
    print("PASS: input expiry, simulation clock reset, recovery and target cancellation")


def main():
    rclpy.init()
    node = rclpy.create_node("planning_probe")
    try:
        verify(Fixture(node))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
