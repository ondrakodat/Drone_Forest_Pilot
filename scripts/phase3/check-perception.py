"""Verify normalized camera and LiDAR data, IMU alignment or stream expiry."""

import argparse
from bisect import bisect_left
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from forestpilot_health.relay import stamp_ns
from forestpilot_interfaces.msg import InputStatus


def bracketed_by_imu(stamp, imu_stamps, tolerance_ns=50_000_000):
    index = bisect_left(imu_stamps, stamp)
    if index < len(imu_stamps) and imu_stamps[index] == stamp:
        return True
    return (
        0 < index < len(imu_stamps)
        and stamp - imu_stamps[index - 1] <= tolerance_ns
        and imu_stamps[index] - stamp <= tolerance_ns
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("expected", choices=["live", "unavailable"])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("sitl_perception_probe")
    try:
        check(node, args.expected)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def check(node, expected):
    frame = "oakd_optical_frame"
    input_names = ("rgb", "depth", "lidar")
    health = {}
    samples = {}

    def observe(name, expected_frame, valid):
        def receive(msg):
            stamp = stamp_ns(msg.header.stamp)
            if stamp > 0 and msg.header.frame_id == expected_frame and valid(msg):
                samples.setdefault(name, set()).add(stamp)

        return receive

    def valid_depth(msg):
        if msg.encoding != "32FC1" or msg.step != msg.width * 4 or msg.is_bigendian:
            return False
        depth = np.frombuffer(msg.data, dtype="<f4")
        return depth.size == msg.width * msg.height and np.isfinite(depth).any() and not np.isinf(depth).any()

    def valid_depth_cloud(msg):
        points = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        return points.size > 0 and np.isfinite(points).all() and (points[:, 2] > 0).all()

    def valid_lidar(msg):
        points = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        if not (points.size > 0 and np.isfinite(points).all()):
            return False
        distances = np.linalg.norm(points - [0.16, 0, 0.34], axis=1)
        return msg.is_dense and (distances >= 0.1999).all() and (distances <= 20.0001).all()

    streams = {
        "rgb/image": (Image, frame, lambda msg: msg.encoding == "rgb8" and len(msg.data) == 1920 * 1080 * 3),
        "depth/image": (Image, frame, valid_depth),
        "depth/camera_info": (CameraInfo, frame, lambda msg: (msg.width, msg.height) == (640, 480) and msg.p[0] > 0),
        "depth/points": (PointCloud2, frame, valid_depth_cloud),
        "points": (PointCloud2, "base_link", valid_lidar),
        "imu": (Imu, "imu_link", lambda _: True),
    }
    for name in input_names:
        node.create_subscription(InputStatus, f"/forestpilot/health/{name}",
                                 lambda msg: health.update({msg.input_name: msg}), 5)
    if expected == "live":
        transforms = Buffer()
        listener = TransformListener(transforms, node)
        for name, (kind, expected_frame, valid) in streams.items():
            node.create_subscription(
                kind, f"/forestpilot/sensors/{name}", observe(name, expected_frame, valid), qos_profile_sensor_data,
            )

    try:
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
            if expected == "unavailable":
                if len(health) == len(input_names) and all(
                    stamp_ns(msg.last_valid_stamp) > 0 and msg.state in (InputStatus.STALE, InputStatus.INVALID)
                    for msg in health.values()
                ):
                    print("PASS: camera and LiDAR inputs became unavailable after SITL stopped")
                    return
                continue
            if len(samples) != len(streams) or not all(len(stamps) >= 2 for stamps in samples.values()):
                continue
            depth_stamps = samples["depth/image"] & samples["depth/camera_info"] & samples["depth/points"]
            if not depth_stamps or len(health) != len(input_names) or any(
                msg.state != InputStatus.VALID for msg in health.values()
            ):
                continue
            imu_stamps = sorted(samples["imu"])
            if any(not any(bracketed_by_imu(stamp, imu_stamps) for stamp in stamps)
                   for stamps in (depth_stamps, samples["rgb/image"], samples["points"])):
                continue
            try:
                transform = transforms.lookup_transform("imu_link", frame, Time(nanoseconds=max(depth_stamps)))
                lidar_mount = transforms.lookup_transform("imu_link", "lidar_link", Time(nanoseconds=max(samples["points"])))
            except TransformException:
                continue
            assert abs(transform.transform.translation.x - 0.13233) < 1e-6
            assert abs(lidar_mount.transform.translation.z - 0.34) < 1e-6
            print("PASS: normalized RGB, synchronized metric depth and calibration, optical XYZ and camera TF")
            print("PASS: filtered LiDAR XYZ in base_link, with both camera streams and LiDAR aligned to bracketing IMU samples")
            return
        raise RuntimeError(f"expected {expected}; received samples {list(samples)}, health: {health}")
    finally:
        if expected == "live":
            listener.unregister()


if __name__ == "__main__":
    main()
