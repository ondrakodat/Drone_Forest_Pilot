"""Validate stamped odometry and publish the normalized pose and odometry."""

from math import isfinite

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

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
        parent = self.declare_parameter("odom_frame", "odom").value
        child = self.declare_parameter("base_frame", "base_link").value
        if not parent or not child or parent == child:
            raise ValueError("odom_frame and base_frame must be distinct nonempty frames")
        self.pose = self.create_publisher(
            PoseWithCovarianceStamped, "localization/pose", qos_profile_sensor_data
        )
        self.add_input(
            "localization", Odometry, "input/odometry", "localization/odometry",
            lambda msg: validate_odometry(msg, parent, child), self.publish_pose,
        )

    def publish_pose(self, odometry):
        self.pose.publish(PoseWithCovarianceStamped(header=odometry.header, pose=odometry.pose))


def main(args=None):
    run_node(LocalizationMonitor, args)
