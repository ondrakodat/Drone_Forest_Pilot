"""Verify live X500 camera streams and healthy Gazebo inputs in ROS 2."""

from math import isfinite
from struct import iter_unpack
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu

from forestpilot_interfaces.msg import SafetyStatus


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def valid_image(image, width, height, encoding, bytes_per_pixel):
    return (
        image.header.frame_id == "camera_link"
        and (image.width, image.height, image.encoding) == (width, height, encoding)
        and image.step == width * bytes_per_pixel
        and len(image.data) == image.step * height
    )


def valid_depth(image):
    if not valid_image(image, 640, 480, "32FC1", 4):
        return False
    floats = ">f" if image.is_bigendian else "<f"
    return any(isfinite(value) and 0.2 <= value <= 19.1 for (value,) in iter_unpack(floats, image.data))


def valid_camera_info(info, width, height):
    return (
        info.header.frame_id == "camera_link"
        and (info.width, info.height) == (width, height)
        and all(isfinite(focal_length) and focal_length > 0 for focal_length in (info.k[0], info.k[4]))
    )


def main():
    rclpy.init()
    node = rclpy.create_node("sitl_sensor_probe")
    stamps = {}
    ready = set()
    safety_healthy = False

    def observe(name, valid):
        def receive(msg):
            if name in ready or not valid(msg):
                return
            stamp = stamp_ns(msg.header)
            if stamp > stamps.get(name, 0):
                if name in stamps:
                    ready.add(name)
                stamps[name] = stamp

        return receive

    def receive_safety(msg):
        nonlocal safety_healthy
        safety_healthy = msg.inputs_healthy

    streams = {
        "imu": (Imu, lambda msg: msg.header.frame_id == "imu_link"),
        "odometry": (Odometry, lambda msg: (msg.header.frame_id, msg.child_frame_id) == ("odom", "base_link")),
        "camera/rgb/image_raw": (Image, lambda msg: valid_image(msg, 1920, 1080, "rgb8", 3)),
        "camera/rgb/camera_info": (CameraInfo, lambda msg: valid_camera_info(msg, 1920, 1080)),
        "camera/depth/image_raw": (Image, valid_depth),
        "camera/depth/camera_info": (CameraInfo, lambda msg: valid_camera_info(msg, 640, 480)),
    }
    for name, (message_type, valid) in streams.items():
        node.create_subscription(message_type, f"/forestpilot/input/{name}", observe(name, valid), qos_profile_sensor_data)
    node.create_subscription(SafetyStatus, "/forestpilot/safety/status", receive_safety, 5)

    try:
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
            if ready == streams.keys() and safety_healthy:
                print("PASS: live RGB, depth, camera info, IMU and odometry with advancing timestamps and expected frames")
                print("PASS: ForestPilot's simulation clock and core input validation are healthy")
                return
        raise RuntimeError(f"missing valid samples: {sorted(streams.keys() - ready)}; core healthy: {safety_healthy}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
