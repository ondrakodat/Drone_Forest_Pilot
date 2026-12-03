"""Serve independent geometric clearance for the latest fresh occupancy revision."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from forestpilot_health.relay import SECOND_NS, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import OccupancyGrid3D
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import CollisionResult, swept_clearance, vehicle_padding
from forestpilot_mapping.snapshot import OccupancySnapshot, occupancy_message
from forestpilot_planning.candidate import validate_candidate

RESULT = CheckClearance.Response


class ClearanceServer(Node):
    def __init__(self):
        super().__init__("clearance_server")
        self.frame = self.declare_parameter("map_frame", "odom").value
        if not self.frame or self.frame.startswith("/"):
            raise ValueError("map_frame must be nonempty and have no leading slash")
        self.padding = vehicle_padding(
            self.declare_parameter("vehicle_dimensions_m", [0.66, 0.66, 0.72]).value,
            self.declare_parameter("safety_margin_m", 0.10).value,
            self.declare_parameter("uncertainty_m", 0.05).value,
        )
        self.max_points = self.declare_parameter("max_path_points", 512).value
        self.max_cells = self.declare_parameter("max_voxel_checks", 200_000).value
        if self.max_points < 2 or self.max_cells <= 0:
            raise ValueError("max_path_points must be at least two and max_voxel_checks positive")
        self.max_age = round(seconds_parameter(self, "max_map_age_sec", 1.0) * SECOND_NS)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.snapshot = None
        self.received_at = 0
        self.latest_revision = 0
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.reset_epoch,
        )
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid3D, "mapping/occupancy", self.receive_map, qos, raw=True)
        self.create_service(CheckClearance, "safety/check_clearance", self.check)
        self.diagnostics = self.create_publisher(DiagnosticArray, "safety/clearance/diagnostics", 5)
        self.get_logger().info(f"checking {self.frame} with an envelope half-width of {self.padding:.3f} m")

    def reset_epoch(self, _):
        self.snapshot = None
        self.received_at = 0

    def receive_map(self, data):
        try:
            message = occupancy_message(data)
            if message.revision <= self.latest_revision:
                return
            snapshot = OccupancySnapshot(message)
            if snapshot.frame != self.frame:
                raise ValueError(f"expected occupancy frame {self.frame}")
            if self.snapshot is not None and snapshot.observed_count and snapshot.stamp < self.snapshot.stamp:
                raise ValueError("occupancy time regressed within the current clock epoch")
        except ValueError as error:
            self.reset_epoch(None)
            self.get_logger().warning(f"occupancy snapshot rejected: {error}", throttle_duration_sec=5.0)
            return
        self.latest_revision = message.revision
        self.snapshot = snapshot if snapshot.observed_count else None
        self.received_at = self.steady.now().nanoseconds

    def fresh_map(self, ros_now):
        return (self.snapshot is not None and 0 < self.snapshot.stamp <= ros_now
                and ros_now - self.snapshot.stamp <= self.max_age
                and self.steady.now().nanoseconds - self.received_at <= self.max_age)

    def evaluate(self, candidate, ros_now):
        if not self.fresh_map(ros_now):
            return CollisionResult(RESULT.MAP_UNAVAILABLE, "no fresh occupancy snapshot")
        snapshot = self.snapshot
        if candidate.map_revision != snapshot.revision:
            return CollisionResult(RESULT.MAP_UNAVAILABLE, f"latest occupancy revision is {snapshot.revision}")
        if len(candidate.points) > self.max_points:
            return CollisionResult(RESULT.INVALID_CANDIDATE, "candidate exceeds the trajectory point limit")
        reason = validate_candidate(candidate, self.frame, snapshot.revision, ros_now)
        if reason:
            return CollisionResult(RESULT.INVALID_CANDIDATE, reason)
        positions = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in candidate.points]
        return swept_clearance(snapshot, positions, self.padding, self.max_cells)

    def check(self, request, response):
        candidate = request.candidate
        result = self.evaluate(candidate, self.get_clock().now().nanoseconds)
        checked_at = self.get_clock().now()
        if result.code == RESULT.CLEAR:
            if not self.fresh_map(checked_at.nanoseconds):
                result = CollisionResult(RESULT.MAP_UNAVAILABLE, "occupancy expired during the check", result.checked_cells)
            elif checked_at.nanoseconds >= stamp_ns(candidate.expires_at):
                result = CollisionResult(RESULT.INVALID_CANDIDATE, "candidate expired during the check", result.checked_cells)

        response.checked_at = checked_at.to_msg()
        response.trajectory_id = candidate.trajectory_id
        response.map_revision = self.snapshot.revision if self.snapshot is not None else 0
        response.result = result.code
        response.detail = result.detail
        info = DiagnosticArray(status=[DiagnosticStatus(
            level=DiagnosticStatus.OK if result.code == RESULT.CLEAR else DiagnosticStatus.WARN,
            name=self.get_fully_qualified_name(), message=result.detail,
            values=[
                KeyValue(key="result", value=str(result.code)),
                KeyValue(key="trajectory_id", value=str(response.trajectory_id)),
                KeyValue(key="map_revision", value=str(response.map_revision)),
                KeyValue(key="checked_cells", value=str(result.checked_cells)),
                KeyValue(key="padding_m", value=f"{self.padding:.6f}"),
            ],
        )])
        info.header.stamp = response.checked_at
        self.diagnostics.publish(info)
        return response


def main(args=None):
    run_node(ClearanceServer, args)
