"""Verify actual Gazebo input and a typed PX4 telemetry fixture over ROS 2."""

import time

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleStatus
from rclpy.qos import qos_profile_sensor_data

from forestpilot_interfaces.msg import SafetyStatus, VehicleState
from forestpilot_px4.telemetry import STATUS_TOPIC


def main():
    rclpy.init()
    node = rclpy.create_node("phase1_adapters_probe")
    latest = {}

    def remember(name):
        def receive(msg):
            latest[name] = msg

        return receive

    node.create_subscription(SafetyStatus, "/forestpilot/safety/status", remember("safety"), 5)
    node.create_subscription(VehicleState, "/forestpilot/vehicle/state", remember("vehicle"), 5)
    node.create_subscription(
        Odometry, "/forestpilot/localization/odometry", remember("odometry"),
        qos_profile_sensor_data,
    )
    publisher = node.create_publisher(VehicleStatus, STATUS_TOPIC, qos_profile_sensor_data)
    sample = VehicleStatus(
        arming_state=VehicleStatus.ARMING_STATE_DISARMED,
        nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LOITER,
    )

    def publish_px4_status():
        sample.timestamp = time.monotonic_ns() // 1000
        publisher.publish(sample)

    def wait_for(description, check, send=None):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if send:
                send()
            rclpy.spin_once(node, timeout_sec=0.1)
            if check():
                return
        raise RuntimeError(f"{description} not observed, last topics: {latest!r}")

    def gazebo_inputs_are_healthy():
        return (
            "safety" in latest and latest["safety"].inputs_healthy
            and "odometry" in latest and latest["odometry"].header.frame_id == "odom"
            and latest["odometry"].child_frame_id == "base_link"
        )

    def vehicle_is_disconnected():
        return "vehicle" in latest and not latest["vehicle"].connected

    def vehicle_is_holding():
        return (
            "vehicle" in latest and latest["vehicle"].connected
            and not latest["vehicle"].armed and latest["vehicle"].mode == VehicleState.MODE_HOLD
        )

    try:
        wait_for("Gazebo IMU, clock and ground truth", gazebo_inputs_are_healthy)
        print("PASS: live Gazebo Harmonic bridges supplied valid IMU and odometry")
        wait_for("disconnected PX4 at startup", vehicle_is_disconnected)
        wait_for("normalized disarmed PX4 hold state", vehicle_is_holding, publish_px4_status)
        wait_for("disconnected PX4 after report expiry", vehicle_is_disconnected)
        print("PASS: DDS VehicleStatus input was translated and expired without updates")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
