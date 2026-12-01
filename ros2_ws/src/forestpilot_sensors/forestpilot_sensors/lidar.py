"""Validate LiDAR clouds and express filtered XYZ in a configured ROS frame."""

from math import isfinite

import numpy as np
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_sensor_msgs import transform_points

from forestpilot_health.relay import InputRelay, run_node, stamp_ns
from forestpilot_sensors.points import read_xyz, xyz_cloud


def filter_xyz(points, minimum, maximum, stride):
    points = points[np.isfinite(points).all(axis=1)]
    with np.errstate(over="ignore"):
        distance = np.hypot(np.hypot(points[:, 0], points[:, 1]), points[:, 2])
    return points[(distance >= minimum) & (distance < maximum)][::stride]


def target_cloud(buffer, frame, header, points):
    stamp = stamp_ns(header.stamp)
    if stamp <= 0:
        raise ValueError("missing or invalid acquisition stamp")
    if frame != header.frame_id:
        transform = buffer.lookup_transform(frame, header.frame_id, Time(nanoseconds=stamp))
        points = transform_points(points, transform.transform)
    with np.errstate(over="ignore", invalid="ignore"):
        points = points.astype(np.float32, copy=False)
    points = points[np.isfinite(points).all(axis=1)]
    if not points.size:
        raise ValueError("cloud contains no valid XYZ points after filtering and transformation")
    return xyz_cloud(Header(stamp=header.stamp, frame_id=frame), points)


class LidarProcessor(InputRelay):
    def __init__(self):
        super().__init__("lidar_processor")
        self.source = self.declare_parameter("lidar_frame", "lidar_link").value
        self.target = self.declare_parameter("target_frame", "base_link").value
        self.minimum = self.declare_parameter("min_range_m", 0.2).value
        self.maximum = self.declare_parameter("max_range_m", 20.0).value
        self.stride = self.declare_parameter("point_stride", 1).value
        if any(not frame or frame.startswith("/") for frame in (self.source, self.target)):
            raise ValueError("expected nonempty LiDAR and target frames without leading slashes")
        if not (0 < self.minimum < self.maximum and isfinite(self.maximum)) or self.stride <= 0:
            raise ValueError("expected a finite positive range interval and a positive point_stride")

        self.transforms = Buffer()
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=lambda _: self.transforms.clear(),
        )
        self.listener = TransformListener(self.transforms, self)
        self.observe = self.add_monitor("lidar")
        self.output = self.create_publisher(PointCloud2, "sensors/points", qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "input/lidar/points", self.receive, qos_profile_sensor_data)

    def receive(self, message):
        try:
            if message.header.frame_id != self.source:
                raise ValueError(f"expected LiDAR frame {self.source}")
            points = filter_xyz(read_xyz(message), self.minimum, self.maximum, self.stride)
            cloud = target_cloud(self.transforms, self.target, message.header, points)
        except TransformException:
            self.observe(message.header.stamp, f"no transform from {self.source} to {self.target} at acquisition time")
        except ValueError as error:
            self.observe(message.header.stamp, str(error))
        else:
            self.observe(message.header.stamp, "", lambda: self.output.publish(cloud))


def main(args=None):
    run_node(LidarProcessor, args)
