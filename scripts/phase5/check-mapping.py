"""Verify live occupancy and its RViz inputs, or exercise mapper fault cases."""

import argparse
from collections import Counter
from pathlib import Path
from statistics import median
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Quaternion, Transform, TransformStamped, Vector3
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import InputStatus, OccupancyGrid3D
from forestpilot_mapping.snapshot import CellState, OccupancySnapshot
from forestpilot_sensors.points import xyz_cloud

PREFIX = "/forestpilot/"


def wait_for(node, predicate, description, send=None, timeout=40):
    deadline = time.monotonic() + timeout
    next_send = 0.0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if send and now >= next_send:
            send()
            next_send = now + 0.05
        rclpy.spin_once(node, timeout_sec=0.02 if send else 0.25)
        value = predicate()
        if value:
            return value
    raise RuntimeError(description)


def mapper_memory():
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            arguments = path.read_bytes().split(b"\0")
            if any(arg.endswith(b"/lib/forestpilot_mapping/occupancy_mapper") for arg in arguments):
                lines = (path.parent / "status").read_text().splitlines()
                return ", ".join(line.replace("\t", " ") for line in lines if line.startswith(("VmRSS:", "VmHWM:")))
        except OSError:
            continue
    return "mapper process memory unavailable in this container"


def check_live(node, sample_count, tree, require_free):
    metrics = []
    products = {}
    persistent = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def record_metrics(message):
        sample = {entry.key: int(entry.value) if entry.key == "revision" else float(entry.value)
                  for entry in message.status[0].values}
        metrics.append((time.monotonic(), stamp_ns(message.header.stamp), sample))

    for kind, name in ((OccupancyGrid3D, "occupancy"), (MarkerArray, "markers"), (OccupancyGrid, "slice")):
        node.create_subscription(kind, PREFIX + "mapping/" + name, lambda msg, key=name: products.update({key: msg}), persistent)
    node.create_subscription(DiagnosticArray, PREFIX + "mapping/diagnostics", record_metrics, 5)
    wait_for(node, lambda: len(metrics) >= sample_count and len(products) == 3, "missing live mapping data or diagnostics")
    message = products["occupancy"]
    snapshot = OccupancySnapshot(message)
    assert snapshot.frame == "odom" and snapshot.stamp > 0
    states = Counter(voxel.state for voxel in message.voxels)
    free = states[CellState.FREE]
    occupied = states[CellState.OCCUPIED]
    unknown = int(np.prod(snapshot.size)) - free - occupied
    assert min(occupied, unknown) > 0
    if require_free:
        assert free > 0
    if tree:
        centers = [snapshot.center(voxel.index) for voxel in message.voxels if voxel.state == CellState.OCCUPIED]
        assert any(abs(x - tree[0]) <= 0.6 and abs(y - tree[1]) <= 0.6 and z >= 0.4 for x, y, z in centers)
    adds = {marker.ns for marker in products["markers"].markers if marker.action == Marker.ADD}
    assert {"occupied", "bounds"} <= adds
    if require_free:
        assert "free" in adds
    slice_data = products["slice"]
    assert slice_data.header.frame_id == snapshot.frame
    assert (slice_data.info.width, slice_data.info.height) == snapshot.size[:2]
    assert -1 in slice_data.data
    assert set(slice_data.data) <= {-1, 0, 100}
    assert all(new[1] > old[1] and new[2]["revision"] > old[2]["revision"] for old, new in zip(metrics, metrics[1:]))
    wall_hz = (len(metrics) - 1) / (metrics[-1][0] - metrics[0][0])
    sim_hz = (len(metrics) - 1) * SECOND_NS / (metrics[-1][1] - metrics[0][1])
    print(f"PASS: revision {snapshot.revision}, {free} free, {occupied} occupied, {unknown} unknown voxels; valid RViz products")
    print(f"Updates: {wall_hz:.2f} per wall second, {sim_hz:.2f} per simulated second over {len(metrics)} samples")
    for name in ("cloud_ms", "ray_update_ms", "publish_ms"):
        values = [sample[name] for _, _, sample in metrics]
        print(f"{name}: median {median(values):.3f}, p95 {np.percentile(values, 95):.3f}")
    print(f"Points per update: {int(median(sample['input_points'] for _, _, sample in metrics))}; "
          f"{int(metrics[-1][2]['cell_table_bytes'])} bytes for the voxel dictionary table; {mapper_memory()}")


def check_faults(node, with_lidar):
    clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
    status = node.create_publisher(InputStatus, PREFIX + "health/localization", 5)
    cloud = node.create_publisher(PointCloud2, PREFIX + "sensors/depth/points", qos_profile_sensor_data)
    lidar = node.create_publisher(PointCloud2, PREFIX + "input/lidar/points", qos_profile_sensor_data) if with_lidar else None
    transforms = TransformBroadcaster(node)
    latest = None
    now_ns = 8 * SECOND_NS
    display = {}

    def receive(message):
        nonlocal latest
        latest = message

    node.create_subscription(OccupancyGrid3D, PREFIX + "mapping/occupancy", receive, 5)
    node.create_subscription(MarkerArray, PREFIX + "mapping/markers", lambda msg: display.update(markers=msg), 5)
    node.create_subscription(OccupancyGrid, PREFIX + "mapping/slice", lambda msg: display.update(slice=msg), 5)

    def send(z=2.25, *, tf=True, valid=True, y=0.5, publish_cloud=True,
             lidar_point=None, lidar_tf=True, lidar_frame="probe_lidar", lidar_delay_ns=0):
        nonlocal now_ns
        now_ns += 50_000_000
        stamp = Time(nanoseconds=now_ns).to_msg()
        clock.publish(Clock(clock=stamp))
        report = InputStatus(input_name="localization", state=InputStatus.VALID if valid else InputStatus.INVALID)
        report.header.stamp = stamp
        report.last_valid_stamp = stamp
        status.publish(report)
        if tf:
            transforms.sendTransform(TransformStamped(
                header=Header(frame_id="odom", stamp=stamp), child_frame_id="probe_optical",
                transform=Transform(translation=Vector3(x=0.5, y=y, z=0.5), rotation=Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)),
            ))
        if publish_cloud:
            cloud.publish(xyz_cloud(Header(frame_id="probe_optical", stamp=stamp), [[0.0, 0.0, z]]))
        if lidar_point is not None:
            if lidar_tf:
                transforms.sendTransform(TransformStamped(
                    header=Header(frame_id="odom", stamp=stamp), child_frame_id="probe_lidar",
                    transform=Transform(translation=Vector3(x=4.5, y=4.5, z=0.5), rotation=Quaternion(w=1.0)),
                ))
            acquired = Time(nanoseconds=now_ns - lidar_delay_ns).to_msg()
            lidar.publish(xyz_cloud(Header(frame_id=lidar_frame, stamp=acquired), [lidar_point]))

    wait_for(node, lambda: latest and latest.voxels, "missing initial localized cloud", send)
    snapshot = OccupancySnapshot(latest)
    assert snapshot.cell_state((1, 0, 0)) == CellState.FREE
    assert snapshot.cell_state((2, 0, 0)) == CellState.OCCUPIED
    assert snapshot.cell_state((3, 0, 0)) == CellState.UNKNOWN

    def spin_for(duration, emit=None):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if emit:
                emit()
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=0.015)

    spin_for(0.7)
    revision = latest.revision
    for fault in (lambda: send(float("nan")), lambda: send(tf=False), lambda: send(valid=False)):
        spin_for(0.65, fault)
        assert latest.revision == revision
    print("PASS: invalid depth, missing acquisition-time TF and invalid localization left the map unchanged")

    spin_for(0.15, lambda: send(publish_cloud=False))
    send(4.25, tf=False)
    spin_for(0.08)
    send(tf=False, valid=False, publish_cloud=False)
    spin_for(0.08)
    spin_for(0.25, lambda: send(publish_cloud=False))
    assert latest.revision == revision
    print("PASS: localization recovery did not integrate clouds queued before the fault")

    wait_for(node, lambda: latest.revision > revision and not latest.voxels, "clock rewind did not clear map",
             lambda: clock.publish(Clock()))
    assert stamp_ns(latest.header.stamp) == 0

    def reset_display():
        return (len(display) == 2 and stamp_ns(display["slice"].header.stamp) == 0
                and all(stamp_ns(marker.header.stamp) == 0 for marker in display["markers"].markers))

    wait_for(node, reset_display, "clock rewind did not publish reset RViz products")
    assert set(display["slice"].data) == {-1}
    assert {marker.ns: marker.action for marker in display["markers"].markers} == {
        "free": Marker.DELETE, "occupied": Marker.DELETE, "bounds": Marker.ADD,
    }
    reset_revision = latest.revision
    now_ns = SECOND_NS
    wait_for(node, lambda: latest.revision > reset_revision and latest.voxels, "map did not recover after clock rewind",
             lambda: send(y=1.5))
    snapshot = OccupancySnapshot(latest)
    assert snapshot.cell_state((2, 0, 0)) == CellState.UNKNOWN
    assert snapshot.cell_state((2, 1, 0)) == CellState.OCCUPIED
    print("PASS: clock rewind cleared the occupancy and RViz products, then mapped only new observations")

    if not with_lidar:
        return
    spin_for(0.7)
    revision = latest.revision
    point = (-2.25, 0.0, 0.0)
    for options in (
        {"lidar_point": point, "lidar_tf": False},
        {"lidar_point": point, "lidar_frame": "wrong_frame"},
        {"lidar_point": point, "lidar_delay_ns": SECOND_NS},
        {"lidar_point": (float("nan"), 0.0, 0.0)},
        {"lidar_point": (-20.0, 0.0, 0.0)},
    ):
        spin_for(0.65, lambda: send(publish_cloud=False, **options))
        assert latest.revision == revision, options
    wait_for(node, lambda: latest.revision > revision, "bad LiDAR prevented fresh depth integration",
             lambda: send(y=2.5, lidar_point=(-20.0, 0.0, 0.0)))
    assert OccupancySnapshot(latest).cell_state((2, 2, 0)) == CellState.OCCUPIED
    print("PASS: missing LiDAR TF, wrong frame, stale, invalid and max-range returns did not change the map")

    spin_for(0.7)
    revision = latest.revision
    wait_for(node, lambda: latest.revision > revision, "valid LiDAR did not map when depth stopped",
             lambda: send(publish_cloud=False, lidar_point=point))
    snapshot = OccupancySnapshot(latest)
    assert snapshot.cell_state((4, 4, 0)) == CellState.FREE
    assert snapshot.cell_state((3, 4, 0)) == CellState.FREE
    assert snapshot.cell_state((2, 4, 0)) == CellState.OCCUPIED
    assert snapshot.cell_state((1, 4, 0)) == CellState.UNKNOWN
    print("PASS: a recovered LiDAR return mapped from its own translated sensor origin with depth absent")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("check", choices=["live", "faults"])
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--tree", type=float, nargs=2)
    parser.add_argument("--require-free", action="store_true", help="Require free evidence in an open viewing direction")
    parser.add_argument("--with-lidar", action="store_true", help="Exercise optional LiDAR input during mapper faults")
    args = parser.parse_args()
    if args.samples < 2:
        parser.error("--samples needs at least two updates")
    rclpy.init()
    node = rclpy.create_node("mapping_probe")
    try:
        if args.check == "live":
            check_live(node, args.samples, args.tree, args.require_free)
        else:
            check_faults(node, args.with_lidar)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
