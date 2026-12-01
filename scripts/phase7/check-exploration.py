"""Verify frontier selection and mission lifecycle, or observe live forest proposals."""

import argparse
from itertools import product
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from forestpilot_health.relay import SECOND_NS
from forestpilot_interfaces.msg import (
    ExplorationFeedback, ExplorationTarget, InputStatus, MissionStatus, OccupancyGrid3D,
    OccupancyVoxel, TrajectoryCandidate, TrajectoryPoint,
)
from forestpilot_interfaces.srv import CheckClearance

BASE = "/forestpilot/"
RETAINED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Probe:
    def __init__(self, node):
        self.node = node
        self.data = {}
        for kind, name in ((MissionStatus, "status"), (ExplorationTarget, "target"), (Path, "preview_path"),
                           (MarkerArray, "frontiers"), (DiagnosticArray, "summary")):
            node.create_subscription(kind, BASE + "exploration/" + name,
                                     lambda msg, key=name: self.data.update({key: msg}), RETAINED)
        self.commands = {name: node.create_client(Trigger, BASE + "exploration/" + name)
                         for name in ("start", "pause", "abort", "reset")}

    def wait(self, condition, label, send=None, timeout=12):
        deadline = time.monotonic() + timeout
        next_send = 0.0
        while time.monotonic() < deadline:
            if send and time.monotonic() >= next_send:
                send()
                next_send = time.monotonic() + 0.04
            rclpy.spin_once(self.node, timeout_sec=0.02 if send else 0.25)
            value = condition()
            if value:
                return value
        raise RuntimeError(f"{label}, last mission status {self.data.get('status')!r}")

    def call(self, service, request):
        if not service.wait_for_service(timeout_sec=8):
            raise RuntimeError(f"service {service.srv_name} unavailable")
        future = service.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
        if not future.done():
            raise RuntimeError(f"service {service.srv_name} timed out")
        return future.result()

    def command(self, name):
        answer = self.call(self.commands[name], Trigger.Request())
        assert answer.success, answer.message

    def state(self, expected, *, empty=False):
        return ("status" in self.data and self.data["status"].state == expected
                and (not empty or ("target" in self.data and self.data["target"].target_id == 0)))

    def target(self, *, new=0, revision=None):
        target = self.data.get("target")
        path = self.data.get("preview_path")
        if (target is not None and target.target_id not in (0, new) and path and path.poses
                and target.goal.header == path.header and target.goal.pose == path.poses[-1].pose
                and (revision is None or target.map_revision == revision)):
            return target
        return None


class Fixture:
    def __init__(self, node):
        self.clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        self.maps = node.create_publisher(OccupancyGrid3D, BASE + "mapping/occupancy", RETAINED)
        self.poses = node.create_publisher(PoseWithCovarianceStamped, BASE + "localization/pose", qos_profile_sensor_data)
        self.health = node.create_publisher(InputStatus, BASE + "health/localization", 5)
        self.feedback = node.create_publisher(ExplorationFeedback, BASE + "exploration/feedback", 5)
        self.now = 8 * SECOND_NS
        self.revision = 100
        self.variance = 0.0
        self.pose = PoseWithCovarianceStamped()
        self.pose.header.frame_id = "odom"
        self.pose.pose.pose.position = Point(x=2.5, y=3.5, z=3.5)

    def tick(self):
        self.now += 20_000_000
        stamp = Time(nanoseconds=self.now).to_msg()
        self.clock.publish(Clock(clock=stamp))
        report = InputStatus(input_name="localization", state=InputStatus.VALID, last_valid_stamp=stamp)
        report.header.stamp = stamp
        self.health.publish(report)
        self.pose.header.stamp = stamp
        self.pose.pose.covariance[0] = self.variance
        self.poses.publish(self.pose)

    def scene(self, *, wall=False, observed=False):
        self.tick()
        self.revision += 1
        message = OccupancyGrid3D(resolution=1.0, size=(13, 13, 7), revision=self.revision)
        message.header = self.pose.header
        for x, y, z in product(range(13), range(13), range(7)):
            inside = (1 <= y <= 5 or 7 <= y <= 11) and 1 <= z <= 5
            if inside and x >= 8 and not observed:
                continue
            free = inside and 1 <= x <= 7 and (not wall or x != 5)
            message.voxels.append(OccupancyVoxel(
                index=(x, y, z), state=OccupancyVoxel.FREE if free else OccupancyVoxel.OCCUPIED,
            ))
        self.maps.publish(message)

    def navigation(self, target, state, *, offset=0):
        self.feedback.publish(ExplorationFeedback(
            header=self.pose.header, target_id=target.target_id + offset,
            map_revision=target.map_revision, state=state,
        ))


def tick_for(probe, fixture, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        fixture.tick()
        for _ in range(3):
            rclpy.spin_once(probe.node, timeout_sec=0.015)


def check_fixture(probe, fixture):
    probe.wait(lambda: probe.state(MissionStatus.IDLE), "missing idle status")
    probe.command("start")
    probe.wait(lambda: probe.state(MissionStatus.INITIALIZING), "missing startup without inputs")
    fixture.scene()
    target = probe.wait(lambda: probe.target(revision=fixture.revision), "no reachable target", fixture.tick)
    path = probe.data["preview_path"]
    assert len(path.poses) >= 2 and path.poses[0].pose.position.x == 2.5
    assert path.poses[-1].pose == target.goal.pose and target.goal.pose.position.x < 7.0
    probe.wait(lambda: "frontiers" in probe.data and len(probe.data["frontiers"].markers[0].points) == 2,
               "frontier markers did not represent both groups", fixture.tick)
    route = TrajectoryCandidate(header=fixture.pose.header, trajectory_id=target.target_id, map_revision=target.map_revision,
                                expires_at=Time(nanoseconds=fixture.now + 3 * SECOND_NS).to_msg())
    for index, waypoint in enumerate(path.poses):
        sample = TrajectoryPoint(pose=waypoint.pose)
        sample.time_from_start.nanosec = index * 100_000_000
        route.points.append(sample)
    verifier = probe.node.create_client(CheckClearance, BASE + "safety/check_clearance")
    proof = probe.call(verifier, CheckClearance.Request(candidate=route))
    assert proof.result == CheckClearance.Response.CLEAR and proof.map_revision == target.map_revision, proof
    print("PASS: reachable observation poses, two frontier groups, and a preview accepted by independent clearance")

    fixture.navigation(target, ExplorationFeedback.STARTED, offset=1)
    tick_for(probe, fixture, 0.12)
    assert probe.state(MissionStatus.TARGET_SELECTED)
    fixture.navigation(target, ExplorationFeedback.STARTED)
    probe.wait(lambda: probe.state(MissionStatus.NAVIGATING), "matching navigation feedback did not start phase", fixture.tick)
    fixture.navigation(target, ExplorationFeedback.REACHED)
    tick_for(probe, fixture, 0.12)
    assert probe.state(MissionStatus.NAVIGATING)
    fixture.pose.pose.pose = target.goal.pose
    tick_for(probe, fixture, 0.12)
    fixture.navigation(target, ExplorationFeedback.REACHED)
    target = probe.wait(lambda: probe.target(new=target.target_id), "reached target was not replaced", fixture.tick)

    fixture.pose.pose.pose.position = Point(x=2.5, y=3.5, z=3.5)
    fixture.scene(wall=True)
    probe.wait(lambda: probe.state(MissionStatus.REPLANNING, empty=True), "obsolete target survived the changed map", fixture.tick)
    fixture.scene()
    target = probe.wait(lambda: probe.target(revision=fixture.revision), "replacement map did not recover", fixture.tick)
    fixture.navigation(target, ExplorationFeedback.BLOCKED)
    probe.wait(lambda: probe.target(new=target.target_id), "blocked active viewpoint did not trigger a replacement", fixture.tick)
    fixture.variance = 0.36
    probe.wait(lambda: probe.state(MissionStatus.PAUSED, empty=True), "uncertain localization did not revoke target", fixture.tick)
    fixture.variance = 0.0
    probe.wait(lambda: probe.target(revision=fixture.revision), "confident localization did not resume", fixture.tick)
    fixture.clock.publish(Clock())
    probe.wait(lambda: probe.state(MissionStatus.PAUSED, empty=True), "clock rewind left the target latched")
    fixture.now = SECOND_NS
    fixture.scene()
    probe.wait(lambda: probe.target(revision=fixture.revision), "new simulation epoch did not recover", fixture.tick)
    probe.command("pause")
    tick_for(probe, fixture, 0.15)
    assert probe.state(MissionStatus.PAUSED, empty=True)
    probe.command("start")
    fixture.scene(observed=True)
    probe.wait(lambda: probe.state(MissionStatus.COMPLETED, empty=True), "fully observed map did not complete", fixture.tick)
    report = probe.wait(lambda: probe.data.get("summary"), "missing completed summary")
    summary = {item.key: item.value for item in report.status[0].values}
    assert int(summary["targets_reached"]) == 1 and int(summary["replans"]) >= 1
    print("PASS: matching feedback, arrival geometry, changed map, low-confidence pause, operator pause, and mission summary")

    probe.command("reset")
    fixture.pose.pose.pose.position = Point(x=8.5, y=3.5, z=3.5)
    fixture.scene()
    tick_for(probe, fixture, 0.12)
    probe.command("start")
    probe.wait(lambda: probe.state(MissionStatus.FAILED, empty=True), "unreachable exploration did not stagnate", fixture.tick)
    assert "stagnated" in probe.data["status"].detail
    probe.command("reset")
    probe.command("start")
    probe.command("abort")
    probe.wait(lambda: probe.state(MissionStatus.ABORTED, empty=True), "abort did not produce terminal state", fixture.tick)
    print("PASS: unreachable space stayed incomplete, stagnation failed the mission, and abort was terminal")


def check_live(probe):
    probe.command("start")
    status = probe.wait(lambda: probe.data.get("status") if probe.state(MissionStatus.EXPLORING)
                        or probe.state(MissionStatus.TARGET_SELECTED) else None,
                        "no exploration decision from the Gazebo map", timeout=35)
    markers = probe.wait(lambda: probe.data.get("frontiers"), "frontier visualization unavailable")
    assert all(item.header.frame_id == "odom" for item in markers.markers)
    if status.state == MissionStatus.TARGET_SELECTED:
        goal = probe.wait(probe.target, "selected live target was not published")
        print(f"PASS: live Gazebo map selected an observation pose for revision {goal.map_revision}")
    else:
        assert status.target_id == 0 and not any(marker.ns == "observation" and marker.action == Marker.ADD for marker in markers.markers)
        print(f"PASS: live Gazebo mission withheld a target ({status.detail})")
    probe.command("abort")
    probe.wait(lambda: probe.state(MissionStatus.ABORTED, empty=True), "live mission did not clear on abort")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("check", choices=["fixture", "live"])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("exploration_probe")
    try:
        probe = Probe(node)
        if args.check == "fixture":
            check_fixture(probe, Fixture(node))
        else:
            check_live(probe)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
