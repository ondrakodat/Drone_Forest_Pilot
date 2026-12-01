"""Exercise the clearance service with a controlled map or live forest occupancy."""

import argparse
from itertools import product
from math import dist
import time

from diagnostic_msgs.msg import DiagnosticArray
from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel, TrajectoryCandidate, TrajectoryPoint
from forestpilot_interfaces.srv import CheckClearance
from geometry_msgs.msg import Point
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_mapping.snapshot import OccupancySnapshot

PREFIX = "/forestpilot/"
RESULT = CheckClearance.Response
MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def candidate(revision, stamp, positions, *, trajectory_id=12, frame="odom"):
    message = TrajectoryCandidate(trajectory_id=trajectory_id, map_revision=revision)
    message.header.frame_id = frame
    message.header.stamp = Time(nanoseconds=stamp).to_msg()
    message.expires_at = Time(nanoseconds=stamp + 3 * SECOND_NS).to_msg()
    for index, position in enumerate(positions):
        sample = TrajectoryPoint()
        sample.pose.position = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
        sample.time_from_start.sec = index * 2
        message.points.append(sample)
    return message


def ask(node, service, trajectory, timeout=3.0):
    future = service.call_async(CheckClearance.Request(candidate=trajectory))
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        service.remove_pending_request(future)
        raise RuntimeError("clearance service did not respond")
    response = future.result()
    assert response.trajectory_id == trajectory.trajectory_id
    return response


def fixture(revision, stamp, *, empty=False):
    message = OccupancyGrid3D(resolution=1.0, size=(9, 9, 9), revision=revision)
    message.header.frame_id = "odom"
    message.header.stamp = Time(nanoseconds=stamp).to_msg()
    if not empty:
        message.voxels = [
            OccupancyVoxel(index=index, state=OccupancyVoxel.OCCUPIED if index == (4, 4, 4) else OccupancyVoxel.FREE)
            for index in product(range(9), repeat=3) if index != (2, 6, 6)
        ]
    return message


def check_fixture(node, service):
    clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
    maps = node.create_publisher(OccupancyGrid3D, PREFIX + "mapping/occupancy", MAP_QOS)
    diagnostics = []
    node.create_subscription(DiagnosticArray, PREFIX + "safety/clearance/diagnostics", diagnostics.append, 5)
    clear = [(1.5, 2.0, 2.0), (6.5, 2.0, 2.0)]
    stamp = 8 * SECOND_NS

    def publish_map(message, tick):
        clock.publish(Clock(clock=Time(nanoseconds=tick).to_msg()))
        maps.publish(message)

    def match_revision(message, path):
        trajectory = candidate(message.revision, stamp_ns(message.header.stamp), path)
        for _ in range(20):
            publish_map(message, stamp_ns(message.header.stamp))
            time.sleep(0.035)
            result = ask(node, service, trajectory)
            if result.result != RESULT.MAP_UNAVAILABLE:
                assert result.map_revision == message.revision and stamp_ns(result.checked_at) >= stamp_ns(message.header.stamp)
                return result
        raise RuntimeError(f"clearance service did not cache revision {message.revision}")

    assert ask(node, service, candidate(10, stamp, clear)).result == RESULT.MAP_UNAVAILABLE
    initial = fixture(10, stamp)
    assert match_revision(initial, clear).result == RESULT.CLEAR
    cases = (
        ([(1.5, 4.5, 4.5), (6.5, 4.5, 4.5)], RESULT.OCCUPIED),
        ([(1.5, 3.5, 4.5), (6.5, 3.5, 4.5)], RESULT.OCCUPIED),
        ([(1.5, 6.5, 6.5), (6.5, 6.5, 6.5)], RESULT.UNKNOWN),
        ([(0.5, 2.0, 2.0), (6.5, 2.0, 2.0)], RESULT.OUT_OF_BOUNDS),
    )
    for index, (positions, expected) in enumerate(cases, start=20):
        response = ask(node, service, candidate(10, stamp, positions, trajectory_id=index))
        assert response.result == expected, response
    wrong_frame = candidate(10, stamp, clear, frame="map")
    assert ask(node, service, wrong_frame).result == RESULT.INVALID_CANDIDATE
    expired = candidate(10, stamp, clear)
    expired.expires_at = Time(nanoseconds=stamp).to_msg()
    assert ask(node, service, expired).result == RESULT.INVALID_CANDIDATE
    assert any("occupied voxel" in entry.status[0].message for entry in diagnostics)
    print("PASS: known free route, between-sample collision, footprint-only collision, unknown space and bounds")

    stamp += 200_000_000
    assert match_revision(fixture(11, stamp), clear).result == RESULT.CLEAR
    older = ask(node, service, candidate(10, stamp, clear))
    assert older.result == RESULT.MAP_UNAVAILABLE and older.map_revision == 11

    time.sleep(1.15)
    publish_map(fixture(11, stamp), stamp)
    assert ask(node, service, candidate(11, stamp, clear)).result == RESULT.MAP_UNAVAILABLE
    stamp += 200_000_000
    assert match_revision(fixture(12, stamp), clear).result == RESULT.CLEAR

    clock.publish(Clock())
    time.sleep(0.05)
    publish_map(fixture(13, 0, empty=True), 0)
    assert ask(node, service, candidate(12, stamp, clear)).result == RESULT.MAP_UNAVAILABLE
    recovered = fixture(14, SECOND_NS)
    assert match_revision(recovered, clear).result == RESULT.CLEAR
    malformed = fixture(15, SECOND_NS)
    malformed.voxels.append(malformed.voxels[0])
    publish_map(malformed, SECOND_NS)
    time.sleep(0.08)
    assert ask(node, service, candidate(14, SECOND_NS, clear)).result == RESULT.MAP_UNAVAILABLE
    assert match_revision(fixture(15, SECOND_NS), clear).result == RESULT.CLEAR
    print("PASS: stale and superseded revisions fail closed, paused clock duplicates cannot renew them, and rewind recovers")


def check_live(node, service):
    latest = None

    def receive(message):
        nonlocal latest
        latest = message

    node.create_subscription(OccupancyGrid3D, PREFIX + "mapping/occupancy", receive, MAP_QOS)
    deadline = time.monotonic() + 35
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.15)
        message = latest
        if message is None or not message.voxels:
            continue
        snapshot = OccupancySnapshot(message)
        centers = [snapshot.center(voxel.index) for voxel in message.voxels if voxel.state == OccupancyVoxel.OCCUPIED]
        centers = [center for center in centers if 2.0 < center[0] < 14.0 and center[2] >= 0.6]
        if not centers:
            continue
        x, y, z = min(centers, key=lambda point: dist(point, (5.6, 0.4, 1.2)))
        positions = [(x - 0.65, y, z), (x + 0.65, y, z)]
        response = ask(node, service, candidate(snapshot.revision, snapshot.stamp, positions))
        if response.result == RESULT.MAP_UNAVAILABLE:
            continue
        assert response.map_revision == snapshot.revision and response.result == RESULT.OCCUPIED, response
        print(f"PASS: live Gazebo map revision {response.map_revision} rejected the swept path ({response.detail})")
        return
    raise RuntimeError("no occupied trajectory was checked against a live matching map")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("check", choices=["fixture", "live"])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("clearance_probe")
    try:
        service = node.create_client(CheckClearance, PREFIX + "safety/check_clearance")
        if not service.wait_for_service(timeout_sec=15):
            raise RuntimeError("clearance service unavailable")
        if args.check == "fixture":
            check_fixture(node, service)
        else:
            check_live(node, service)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
