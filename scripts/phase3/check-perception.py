"""Verify normalized sensor data or camera expiry in the forest simulation."""

import argparse
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from forestpilot_health.relay import stamp_ns
from forestpilot_interfaces.msg import InputStatus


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
    health = {}
    samples = {}

    def observe(name, valid):
        def receive(msg):
            stamp = stamp_ns(msg.header.stamp)
            if stamp > 0 and msg.header.frame_id == frame and valid(msg):
                samples.setdefault(name, set()).add(stamp)

        return receive

    def valid_depth(msg):
        if msg.encoding != "32FC1" or msg.step != msg.width * 4 or msg.is_bigendian:
            return False
        depth = np.frombuffer(msg.data, dtype="<f4")
        return depth.size == msg.width * msg.height and np.isfinite(depth).any() and not np.isinf(depth).any()

    def valid_cloud(msg):
        points = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        return points.size > 0 and np.isfinite(points).all() and (points[:, 2] > 0).all()

    streams = {
        "rgb/image": (Image, lambda msg: msg.encoding == "rgb8" and len(msg.data) == 1920 * 1080 * 3),
        "depth/image": (Image, valid_depth),
        "depth/camera_info": (CameraInfo, lambda msg: (msg.width, msg.height) == (640, 480) and msg.p[0] > 0),
        "depth/points": (PointCloud2, valid_cloud),
    }
    for name in ("rgb", "depth"):
        node.create_subscription(InputStatus, f"/forestpilot/health/{name}",
                                 lambda msg: health.update({msg.input_name: msg}), 5)
    if expected == "live":
        transforms = Buffer()
        listener = TransformListener(transforms, node)
        for name, (kind, valid) in streams.items():
            node.create_subscription(kind, f"/forestpilot/sensors/{name}", observe(name, valid), qos_profile_sensor_data)

    try:
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
            if expected == "unavailable":
                if len(health) == 2 and all(
                    stamp_ns(msg.last_valid_stamp) > 0 and msg.state in (InputStatus.STALE, InputStatus.INVALID)
                    for msg in health.values()
                ):
                    print("PASS: camera inputs became unavailable after SITL stopped")
                    return
                continue
            if len(samples) != len(streams) or not all(len(stamps) >= 2 for stamps in samples.values()):
                continue
            depth_stamps = samples["depth/image"] & samples["depth/camera_info"] & samples["depth/points"]
            if not depth_stamps or len(health) != 2 or any(msg.state != InputStatus.VALID for msg in health.values()):
                continue
            try:
                transform = transforms.lookup_transform("base_link", frame, Time(nanoseconds=max(depth_stamps)))
            except TransformException:
                continue
            assert abs(transform.transform.translation.x - 0.13233) < 1e-6
            print("PASS: normalized RGB, synchronized metric depth and calibration, optical XYZ and camera TF")
            return
        raise RuntimeError(f"expected {expected}; received samples {list(samples)}, health: {health}")
    finally:
        if expected == "live":
            listener.unregister()


if __name__ == "__main__":
    main()
