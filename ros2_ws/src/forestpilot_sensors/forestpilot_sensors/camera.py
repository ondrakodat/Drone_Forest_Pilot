"""Normalize RGB and metric depth, and project calibrated depth into XYZ."""

from functools import partial
from math import isfinite

import numpy as np
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header

from forestpilot_health.relay import InputRelay, run_node, stamp_ns
from forestpilot_sensors.points import xyz_cloud

RGB_FORMATS = {"rgb8": 3, "bgr8": 3}
DEPTH_FORMATS = {"32FC1": 4, "16UC1": 2}
PAIR_QUEUE_SIZE = 5


def check_image(image, frame, formats):
    if image.header.frame_id != frame:
        raise ValueError(f"expected image frame {frame}")
    if image.encoding not in formats or image.is_bigendian not in (0, 1):
        raise ValueError("unsupported image encoding or byte order")
    if (image.width == 0 or image.height == 0 or image.step < image.width * formats[image.encoding]
            or len(image.data) != image.step * image.height):
        raise ValueError("invalid image dimensions, stride or data length")


def rgb_image(image, frame):
    if image.encoding == "bgr8" or image.step != image.width * 3:
        pixels = np.ndarray(
            (image.height, image.width, 3), dtype=np.uint8,
            buffer=image.data, strides=(image.step, 3, 1),
        )
        image.data = (pixels[..., ::-1] if image.encoding == "bgr8" else pixels).tobytes()
    image.header.frame_id = frame
    image.encoding = "rgb8"
    image.is_bigendian = 0
    image.step = image.width * 3
    return image


def check_calibration(info, image):
    if (info.width, info.height) != (image.width, image.height):
        raise ValueError("depth image and calibration dimensions differ")
    if (info.binning_x > 1 or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset
            or info.roi.width not in (0, info.width) or info.roi.height not in (0, info.height)):
        raise ValueError("expected full-frame unbinned depth calibration")
    fx, skew, cx, tx, cross, fy, cy, ty, px, py, w, tz = info.p
    if (not all(isfinite(value) for value in info.p) or fx <= 0 or fy <= 0
            or (skew, tx, cross, ty, px, py, w, tz) != (0, 0, 0, 0, 0, 0, 1, 0)):
        raise ValueError("expected a rectified depth projection centred at the sensor")
    return fx, fy, cx, cy


def depth_meters(image, minimum, maximum):
    size = DEPTH_FORMATS[image.encoding]
    byte_order = ">" if image.is_bigendian else "<"
    encoding = "f4" if image.encoding == "32FC1" else "u2"
    depth = np.ndarray(
        (image.height, image.width), dtype=byte_order + encoding,
        buffer=image.data, strides=(image.step, size),
    ).astype("<f4")
    if image.encoding == "16UC1":
        depth /= 1000
    valid = np.isfinite(depth) & (depth >= minimum) & (depth <= maximum)
    if not valid.any():
        raise ValueError("depth frame contains no valid measurements")
    depth[~valid] = np.nan
    return depth


def depth_xyz(depth, intrinsics, stride):
    fx, fy, cx, cy = intrinsics
    sampled = depth[::stride, ::stride]
    rows, cols = np.nonzero(np.isfinite(sampled))
    z = sampled[rows, cols]
    with np.errstate(over="ignore", invalid="ignore"):
        points = np.column_stack(((cols * stride - cx) / fx * z, (rows * stride - cy) / fy * z, z))
        points = points.astype(np.float32)
    return points[np.isfinite(points).all(axis=1)]


class CameraProcessor(InputRelay):
    def __init__(self):
        super().__init__("camera_processor")
        self.rgb_frame = self.frame_parameter("rgb_frame", "rgb_optical_frame")
        self.depth_frame = self.frame_parameter("depth_frame", "depth_optical_frame")
        self.rgb_optical_frame = self.frame_parameter("rgb_optical_frame", self.rgb_frame)
        self.depth_optical_frame = self.frame_parameter("depth_optical_frame", self.depth_frame)
        self.minimum = self.declare_parameter("min_depth_m", 0.2).value
        self.maximum = self.declare_parameter("max_depth_m", 19.1).value
        self.stride = self.declare_parameter("pixel_stride", 4).value
        if not (0 < self.minimum < self.maximum and isfinite(self.maximum)) or self.stride <= 0:
            raise ValueError("expected a finite positive depth interval and a positive pixel_stride")

        self.rgb_status = self.add_monitor("rgb")
        self.depth_status = self.add_monitor("depth")
        self.rgb = self.create_publisher(Image, "sensors/rgb/image", qos_profile_sensor_data)
        self.depth = self.create_publisher(Image, "sensors/depth/image", qos_profile_sensor_data)
        self.calibration = self.create_publisher(CameraInfo, "sensors/depth/camera_info", qos_profile_sensor_data)
        self.cloud = self.create_publisher(PointCloud2, "sensors/depth/points", qos_profile_sensor_data)
        self.images = {}
        self.infos = {}
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.clear_pairs,
        )
        self.create_subscription(Image, "input/camera/rgb/image_raw", self.receive_rgb, qos_profile_sensor_data)
        self.create_subscription(
            Image, "input/camera/depth/image_raw", partial(self.match_depth, self.images, self.infos),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo, "input/camera/depth/camera_info", partial(self.match_depth, self.infos, self.images),
            qos_profile_sensor_data,
        )

    def frame_parameter(self, name, default):
        frame = self.declare_parameter(name, default).value
        if not frame or frame.startswith("/"):
            raise ValueError(f"{name} must be a nonempty frame without a leading slash")
        return frame

    def clear_pairs(self, _):
        self.images.clear()
        self.infos.clear()

    def receive_rgb(self, image):
        try:
            check_image(image, self.rgb_frame, RGB_FORMATS)
        except ValueError as error:
            self.rgb_status(image.header.stamp, str(error))
            return

        def publish():
            if self.rgb.get_subscription_count():
                self.rgb.publish(rgb_image(image, self.rgb_optical_frame))

        self.rgb_status(image.header.stamp, "", publish)

    def match_depth(self, pending, counterparts, message):
        try:
            if isinstance(message, Image):
                check_image(message, self.depth_frame, DEPTH_FORMATS)
            elif message.header.frame_id != self.depth_frame:
                raise ValueError(f"expected depth calibration frame {self.depth_frame}")
        except ValueError as error:
            self.depth_status(message.header.stamp, str(error))
            return
        stamp = stamp_ns(message.header.stamp)
        age = self.get_clock().now().nanoseconds - stamp
        if stamp <= 0 or not -self.future_tolerance <= age <= self.max_age:
            self.depth_status(message.header.stamp, "acquisition stamp outside freshness window")
            return
        now = self.steady.now().nanoseconds
        pair = counterparts.pop(stamp, None)
        if pair is None or now - pair[0] > self.max_age:
            pending[stamp] = (now, message)
            if len(pending) > PAIR_QUEUE_SIZE:
                pending.pop(next(iter(pending)))
            return
        pending.pop(stamp, None)
        image, info = (message, pair[1]) if pending is self.images else (pair[1], message)
        self.receive_depth(image, info)

    def receive_depth(self, image, info):
        try:
            intrinsics = check_calibration(info, image)
            depth = depth_meters(image, self.minimum, self.maximum)
        except ValueError as error:
            self.depth_status(image.header.stamp, str(error))
            return

        def publish():
            header = Header(stamp=image.header.stamp, frame_id=self.depth_optical_frame)
            if self.depth.get_subscription_count():
                self.depth.publish(Image(
                    header=header, height=image.height, width=image.width, encoding="32FC1",
                    is_bigendian=0, step=image.width * 4, data=depth.tobytes(),
                ))
            info.header = header
            self.calibration.publish(info)
            points = depth_xyz(depth, intrinsics, self.stride)
            if points.size:
                self.cloud.publish(xyz_cloud(header, points))

        self.depth_status(image.header.stamp, "", publish)


def main(args=None):
    run_node(CameraProcessor, args)
