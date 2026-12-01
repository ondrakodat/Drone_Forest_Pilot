"""Validate and relay an IMU stream using normalized ROS frames and units."""

from math import isfinite

from sensor_msgs.msg import Imu

from forestpilot_health.relay import InputRelay, is_unit_quaternion, run_node


def validate_imu(msg, frame):
    if msg.header.frame_id != frame:
        return f"expected IMU frame {frame}"
    for vector in (msg.linear_acceleration, msg.angular_velocity):
        if not all(isfinite(value) for value in (vector.x, vector.y, vector.z)):
            return "non-finite IMU measurement"
    if msg.linear_acceleration_covariance[0] == -1 or msg.angular_velocity_covariance[0] == -1:
        return "acceleration or angular velocity unavailable"
    if msg.orientation_covariance[0] != -1 and not is_unit_quaternion(msg.orientation):
        return "invalid IMU orientation quaternion"
    for covariance in (
        msg.angular_velocity_covariance, msg.linear_acceleration_covariance, msg.orientation_covariance
    ):
        if covariance[0] == -1:
            continue
        if not all(isfinite(value) for value in covariance) or min(covariance[0::4]) < 0:
            return "invalid IMU covariance"
    return ""


class SensorMonitor(InputRelay):
    def __init__(self):
        super().__init__("sensor_monitor")
        frame = self.declare_parameter("imu_frame", "imu_link").value
        if not frame:
            raise ValueError("imu_frame must be nonempty")
        self.add_input("imu", Imu, "input/imu", "sensors/imu", lambda msg: validate_imu(msg, frame))


def main(args=None):
    run_node(SensorMonitor, args)
