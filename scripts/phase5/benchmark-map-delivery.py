"""Measure steady-clock delivery of localized depth updates on the ROS graph."""

import argparse
from time import monotonic_ns

from geometry_msgs.msg import Quaternion, Transform, TransformStamped, Vector3
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.msg import InputStatus, OccupancyGrid3D
from forestpilot_sensors.points import xyz_cloud

PREFIX = "/forestpilot/"


def measure(node, samples, rate):
    cloud_pub = node.create_publisher(PointCloud2, PREFIX + "sensors/depth/points", qos_profile_sensor_data)
    localization = node.create_publisher(InputStatus, PREFIX + "health/localization", 5)
    broadcaster = TransformBroadcaster(node)
    random = np.random.default_rng(42)
    depth = random.uniform(1.0, 15.0, 12_736)
    points = np.column_stack((depth * random.uniform(-0.65, 0.65, len(depth)),
                              depth * random.uniform(-0.5, 0.16, len(depth)), depth))
    source = xyz_cloud(Header(frame_id="probe_optical"), points)
    transform = Transform(translation=Vector3(x=0.1, y=0.1, z=1.3),
                          rotation=Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5))
    sending = {}
    receive = {name: {} for name in ("occupancy", "markers", "slice")}
    observed = 0
    last_revision = 0

    def send():
        stamp = node.get_clock().now().to_msg()
        identifier = stamp_ns(stamp)
        sending[identifier] = monotonic_ns()
        health = InputStatus(header=Header(stamp=stamp), last_valid_stamp=stamp,
                             input_name="localization", state=InputStatus.VALID)
        localization.publish(health)
        broadcaster.sendTransform(TransformStamped(header=Header(frame_id="odom", stamp=stamp),
                                                   child_frame_id="probe_optical", transform=transform))
        source.header.stamp = stamp
        cloud_pub.publish(source)

    def record(name, stamp):
        identifier = stamp_ns(stamp)
        if identifier in sending:
            receive[name][identifier] = monotonic_ns() - sending[identifier]

    def record_occupancy(message):
        nonlocal observed, last_revision
        record("occupancy", message.header.stamp)
        if message.revision <= last_revision:
            raise RuntimeError("occupancy revision did not advance")
        last_revision = message.revision
        observed = len(message.voxels)

    node.create_subscription(OccupancyGrid3D, PREFIX + "mapping/occupancy", record_occupancy, 5)
    node.create_subscription(MarkerArray, PREFIX + "mapping/markers",
                             lambda msg: record("markers", msg.markers[0].header.stamp), 5)
    node.create_subscription(OccupancyGrid, PREFIX + "mapping/slice",
                             lambda msg: record("slice", msg.header.stamp), 5)
    node.create_timer(1 / rate, send)
    warmup = 4
    timeout = max(40.0, 2 * (samples + warmup) / min(rate, 4))
    deadline = monotonic_ns() + round(timeout * SECOND_NS)
    while monotonic_ns() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        delivered = sorted(set.intersection(*(set(product) for product in receive.values())))
        if len(delivered) >= samples + warmup:
            break
    else:
        raise RuntimeError(f"only {len(delivered)} matched revisions reached all subscribers")

    delivered = delivered[warmup:warmup + samples]
    print(f"DELIVERY: input_hz={rate:g} samples={samples} observed_voxels={observed}")
    for name, product in receive.items():
        durations = [product[stamp] / 1e6 for stamp in delivered]
        median, p95 = np.percentile(durations, (50, 95))
        print(f"{name}: delivery median {median:.3f}, p95 {p95:.3f} ms")
    arrivals = [sending[stamp] + receive["occupancy"][stamp] for stamp in delivered]
    print(f"occupancy deliveries: {(samples - 1) * SECOND_NS / (arrivals[-1] - arrivals[0]):.2f} Hz")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=30)
    parser.add_argument("--rate", type=float, default=20.0)
    args = parser.parse_args()
    if not 2 <= args.samples <= 100 or not 1 <= args.rate <= 30:
        parser.error("--samples must be in [2, 100] and --rate in [1, 30] Hz")
    rclpy.init()
    node = rclpy.create_node("mapping_delivery_probe")
    try:
        measure(node, args.samples, args.rate)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
