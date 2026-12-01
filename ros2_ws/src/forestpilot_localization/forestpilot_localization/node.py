"""Validate stamped odometry and publish the normalized pose and odometry."""

from math import hypot, isfinite

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from forestpilot_health.relay import InputRelay, is_unit_quaternion, run_node


def validate_odometry(msg, parent, child):
    if msg.header.frame_id != parent or msg.child_frame_id != child:
        return f"expected odometry {parent} -> {child}"
    if not is_unit_quaternion(msg.pose.pose.orientation):
        return "invalid pose orientation quaternion"
    for vector in (msg.pose.pose.position, msg.twist.twist.linear, msg.twist.twist.angular):
        if not all(isfinite(value) for value in (vector.x, vector.y, vector.z)):
            return "non-finite pose or twist"
    for covariance in (msg.pose.covariance, msg.twist.covariance):
        if not all(isfinite(value) for value in covariance) or min(covariance[0::7]) < 0:
            return "invalid localization covariance"
    return ""


class LocalizationMonitor(InputRelay):
    def __init__(self):
        super().__init__("localization_monitor")
        self.parent = self.declare_parameter("odom_frame", "odom").value
        self.child = self.declare_parameter("base_frame", "base_link").value
        if self.parent == self.child or any(
            not frame or frame.startswith("/") for frame in (self.parent, self.child)
        ):
            raise ValueError("odom_frame and base_frame must be distinct and nonempty without leading slashes")
        publish_tf = self.declare_parameter("publish_tf", False).value
        self.transforms = TransformBroadcaster(self) if publish_tf else None
        self.observe = self.add_monitor("localization")
        self.odometry = self.create_publisher(Odometry, "localization/odometry", qos_profile_sensor_data)
        self.pose = self.create_publisher(
            PoseWithCovarianceStamped, "localization/pose", qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "input/odometry", self.receive, qos_profile_sensor_data)

    def receive(self, odometry):
        error = validate_odometry(odometry, self.parent, self.child)
        self.observe(odometry.header.stamp, error, lambda: self.publish_localization(odometry))

    def publish_localization(self, odometry):
        pose = odometry.pose.pose
        rotation = pose.orientation
        norm = hypot(rotation.x, rotation.y, rotation.z, rotation.w)
        rotation.x /= norm
        rotation.y /= norm
        rotation.z /= norm
        rotation.w /= norm
        self.odometry.publish(odometry)
        self.pose.publish(PoseWithCovarianceStamped(header=odometry.header, pose=odometry.pose))
        if self.transforms is not None:
            transform = TransformStamped(header=odometry.header, child_frame_id=odometry.child_frame_id)
            transform.transform.translation.x = pose.position.x
            transform.transform.translation.y = pose.position.y
            transform.transform.translation.z = pose.position.z
            transform.transform.rotation = rotation
            self.transforms.sendTransform(transform)


def main(args=None):
    run_node(LocalizationMonitor, args)
