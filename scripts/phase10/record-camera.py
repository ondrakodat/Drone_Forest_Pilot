"""Record sampled RGB frames and acquisition times from the simulated flight camera."""

import argparse
import json
from math import isfinite
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_sensors.camera import RGB_FORMATS, check_image


def record(node, output, stride, interval, timeout, stop_file):
    odometry = None
    last_stamp = 0
    count = 0
    dimensions = None
    interval_ns = round(interval * SECOND_NS)

    def pose(message):
        nonlocal odometry
        odometry = message

    node.create_subscription(Odometry, "/forestpilot/localization/odometry", pose, qos_profile_sensor_data)
    with output.with_suffix(".rgb").open("xb") as frames, output.with_suffix(".jsonl").open("x", encoding="utf-8") as clock:
        def capture(message):
            nonlocal count, last_stamp, dimensions
            stamp = stamp_ns(message.header.stamp)
            if stamp <= last_stamp or (last_stamp and stamp - last_stamp < interval_ns):
                return
            if not message.header.frame_id:
                raise ValueError("the camera frame is missing")
            check_image(message, message.header.frame_id, RGB_FORMATS)
            pixels = np.ndarray((message.height, message.width, 3), dtype=np.uint8, buffer=message.data,
                                strides=(message.step, 3, 1))[::stride, ::stride]
            if message.encoding == "bgr8":
                pixels = pixels[..., ::-1]
            size = pixels.shape[:2]
            if dimensions is not None and size != dimensions:
                raise ValueError("the camera dimensions changed during recording")
            dimensions = size
            frames.write(pixels.tobytes())
            sample = {"stamp_ns": stamp, "width": size[1], "height": size[0], "frame": message.header.frame_id}
            if odometry is not None:
                altitude = odometry.pose.pose.position.z
                if isfinite(altitude):
                    sample["altitude_m"] = altitude
            clock.write(json.dumps(sample) + "\n")
            count += 1
            last_stamp = stamp

        node.create_subscription(Image, "/forestpilot/sensors/rgb/image", capture, qos_profile_sensor_data)
        deadline = monotonic() + timeout
        while monotonic() < deadline and (stop_file is None or not stop_file.exists()):
            rclpy.spin_once(node, timeout_sec=0.25)
    if not count:
        raise RuntimeError("no camera frames were received")
    print(f"CAMERA_RECORDING: frames={count} width={dimensions[1]} height={dimensions[0]}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="File prefix for the raw RGB and timestamp files")
    parser.add_argument("--stride", type=int, default=4)
    parser.add_argument("--interval", type=float, default=0.12, help="Minimum simulated seconds between frames")
    parser.add_argument("--timeout", type=float, default=180.0, help="Maximum wall seconds to record")
    parser.add_argument("--stop-file", type=Path, help="Finish when this path appears")
    args = parser.parse_args()
    if args.stride <= 0 or any(not isfinite(value) or value <= 0 for value in (args.interval, args.timeout)):
        parser.error("stride, interval and timeout must be positive and finite")
    rclpy.init()
    node = rclpy.create_node("sitl_camera_recorder")
    try:
        record(node, args.output, args.stride, args.interval, args.timeout, args.stop_file)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
