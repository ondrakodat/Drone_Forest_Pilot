"""Integrate validated depth clouds with fresh localization at acquisition time."""

from collections import deque
from math import floor, isfinite
from sys import getsizeof
from time import perf_counter, time_ns

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_sensor_msgs import transform_points
from visualization_msgs.msg import MarkerArray

from forestpilot_health.relay import SECOND_NS, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import InputStatus, OccupancyGrid3D
from forestpilot_mapping.grid import SparseOccupancyGrid
from forestpilot_mapping.snapshot import GridGeometry
from forestpilot_mapping_transport import MapProducts
from forestpilot_sensors.points import read_xyz


class OccupancyMapper(Node):
    def __init__(self):
        super().__init__("occupancy_mapper")
        frame = self.declare_parameter("map_frame", "odom").value
        self.depth_frame = self.declare_parameter("depth_frame", "depth_optical_frame").value
        if frame == self.depth_frame or any(not name or name.startswith("/") for name in (frame, self.depth_frame)):
            raise ValueError("map_frame and depth_frame must be distinct, nonempty and have no leading slash")
        self.frame = frame
        geometry = GridGeometry(
            self.declare_parameter("origin", [-18.0, -18.0, -2.0]).value,
            self.declare_parameter("size", [90, 90, 25]).value,
            self.declare_parameter("resolution", 0.4).value,
        )
        height = self.declare_parameter("slice_height_m", 0.6).value
        layer = (height - geometry.origin[2]) / geometry.resolution
        if not 0 <= layer < geometry.size[2]:
            raise ValueError("slice_height_m must lie within the map's vertical bounds")
        self.mapping = SparseOccupancyGrid(geometry)
        self.products = MapProducts(geometry.origin, geometry.size, geometry.resolution, floor(layer))
        self.minimum = self.declare_parameter("min_depth_m", 0.2).value
        self.maximum = self.declare_parameter("max_depth_m", 19.1).value
        self.max_free_rays = self.declare_parameter("max_free_rays", 384).value
        if not (0 < self.minimum < self.maximum and isfinite(self.maximum)) or self.max_free_rays <= 0:
            raise ValueError("expected a finite positive depth interval and a positive max_free_rays")

        self.period_ns = max(1, round(seconds_parameter(self, "update_period_sec", 0.25) * SECOND_NS))
        self.age_ns = round(seconds_parameter(self, "max_age_sec", 0.5) * SECOND_NS)
        self.future_ns = round(seconds_parameter(self, "future_tolerance_sec", 0.05, allow_zero=True) * SECOND_NS)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.pending = deque(maxlen=12)
        self.localization = None
        self.last_attempt = 0
        self.last_stamp = 0
        self.revision = 0
        self.needs_reset = False
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.reset_epoch,
        )
        persistent = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.snapshot = self.create_publisher(OccupancyGrid3D, "mapping/occupancy", persistent)
        self.markers = self.create_publisher(MarkerArray, "mapping/markers", persistent)
        self.slice = self.create_publisher(OccupancyGrid, "mapping/slice", persistent)
        self.diagnostics = self.create_publisher(DiagnosticArray, "mapping/diagnostics", 5)
        self.create_subscription(PointCloud2, "sensors/depth/points", self.receive_cloud, qos_profile_sensor_data)
        self.create_subscription(InputStatus, "health/localization", self.receive_localization, 5)
        self.create_timer(min(0.05, self.period_ns / SECOND_NS), self.update, clock=self.steady)

    def reset_epoch(self, _):
        self.transforms.clear()
        self.pending.clear()
        self.localization = None
        self.last_attempt = 0
        self.last_stamp = 0
        self.mapping.cells.clear()
        self.needs_reset = self.revision > 0

    def fresh(self, stamp, now):
        return now > 0 and stamp > 0 and -self.future_ns <= now - stamp <= self.age_ns

    def receive_cloud(self, message):
        stamp = stamp_ns(message.header.stamp)
        now = self.get_clock().now().nanoseconds
        steady_now = self.steady.now().nanoseconds
        if (message.header.frame_id != self.depth_frame or not self.fresh(stamp, now)
                or not self.valid_pose_stamp(now, steady_now)):
            return
        if stamp <= self.last_stamp or (self.pending and stamp <= self.pending[-1][0]):
            return
        self.pending.append((stamp, steady_now, message))

    def receive_localization(self, message):
        if message.input_name == "localization":
            now = self.get_clock().now().nanoseconds
            steady_now = self.steady.now().nanoseconds
            if not self.valid_pose_stamp(now, steady_now) or message.state != InputStatus.VALID:
                self.pending.clear()
            self.localization = (steady_now, message)

    def valid_pose_stamp(self, now, steady_now):
        if self.localization is None:
            return 0
        received, health = self.localization
        pose_stamp = stamp_ns(health.last_valid_stamp)
        if (health.state != InputStatus.VALID or steady_now - received > self.age_ns
                or not self.fresh(stamp_ns(health.header.stamp), now) or not self.fresh(pose_stamp, now)):
            return 0
        return pose_stamp

    def update(self):
        now = self.get_clock().now()
        if self.needs_reset:
            self.publish_map(Header(frame_id=self.frame, stamp=now.to_msg()))
            self.needs_reset = False
        steady_now = self.steady.now().nanoseconds
        while self.pending and steady_now - self.pending[0][1] > self.age_ns:
            self.pending.popleft()
        if not self.pending or steady_now - self.last_attempt < self.period_ns:
            return
        pose_stamp = self.valid_pose_stamp(now.nanoseconds, steady_now)
        if not pose_stamp:
            return

        for stamp, _, message in reversed(self.pending):
            if stamp > pose_stamp or not self.fresh(stamp, now.nanoseconds):
                continue
            try:
                transform = self.transforms.lookup_transform(self.frame, self.depth_frame, Time(nanoseconds=stamp)).transform
            except TransformException:
                continue
            while self.pending and self.pending[0][0] <= stamp:
                self.pending.popleft()
            self.last_attempt = steady_now
            self.integrate(stamp, message, transform)
            break

    def integrate(self, stamp, message, transform):
        started = perf_counter()
        try:
            points = read_xyz(message)
        except ValueError as error:
            self.get_logger().warning(f"depth cloud rejected: {error}", throttle_duration_sec=5.0)
            return
        valid = np.isfinite(points).all(axis=1) & (points[:, 2] >= self.minimum) & (points[:, 2] <= self.maximum)
        if not valid.any():
            return
        translation = transform.translation
        origin = (translation.x, translation.y, translation.z)
        endpoints = transform_points(points[valid], transform)
        decoded = perf_counter()
        if not self.mapping.integrate(origin, endpoints, self.max_free_rays):
            return
        integrated = perf_counter()
        self.last_stamp = stamp
        header = Header(frame_id=self.frame, stamp=message.header.stamp)
        self.publish_map(header)
        published = perf_counter()
        metrics = {
            "revision": self.revision,
            "input_points": len(points),
            "valid_points": len(endpoints),
            "observed_voxels": len(self.mapping.cells),
            "cell_table_bytes": getsizeof(self.mapping.cells),
            "cloud_ms": round(1000 * (decoded - started), 3),
            "ray_update_ms": round(1000 * (integrated - decoded), 3),
            "publish_ms": round(1000 * (published - integrated), 3),
        }
        self.diagnostics.publish(DiagnosticArray(header=header, status=[DiagnosticStatus(
            level=DiagnosticStatus.OK, name=self.get_fully_qualified_name(), message="Depth observation integrated",
            values=[KeyValue(key=name, value=str(value)) for name, value in metrics.items()],
        )]))

    def publish_map(self, header):
        self.revision = max(self.revision + 1, time_ns())
        self.products.prepare(self.mapping.cells, header.frame_id, header.stamp.sec, header.stamp.nanosec, self.revision)
        self.snapshot.publish(self.products.snapshot())
        self.markers.publish(self.products.markers())
        self.slice.publish(self.products.slice())


def main(args=None):
    run_node(OccupancyMapper, args)
