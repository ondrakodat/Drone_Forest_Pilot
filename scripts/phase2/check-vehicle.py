"""Verify that live PX4 status reaches ROS 2 and expires after SITL stops."""

import argparse
import time

import rclpy
from px4_msgs.msg import VehicleStatus
from rclpy.qos import qos_profile_sensor_data

from forestpilot_interfaces.msg import VehicleState
from forestpilot_px4.telemetry import STATUS_TOPIC


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("expected", choices=["connected", "disconnected"])
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("sitl_vehicle_probe")
    raw_timestamps = set()
    state = None

    def receive_px4(msg):
        if msg.timestamp > 0 and msg.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
            raw_timestamps.add(msg.timestamp)

    def receive_state(msg):
        nonlocal state
        state = msg

    node.create_subscription(VehicleStatus, STATUS_TOPIC, receive_px4, qos_profile_sensor_data)
    node.create_subscription(VehicleState, "/forestpilot/vehicle/state", receive_state, 5)

    try:
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
            if state is None or state.armed:
                continue
            if (
                args.expected == "connected" and state.connected
                and state.mode != VehicleState.MODE_UNKNOWN and len(raw_timestamps) >= 2
            ):
                print(f"PASS: live {STATUS_TOPIC} and disarmed vehicle state (mode {state.mode})")
                return
            if args.expected == "disconnected" and not state.connected and state.mode == VehicleState.MODE_UNKNOWN:
                print("PASS: vehicle status expired after SITL stopped")
                return
        raise RuntimeError(f"expected {args.expected}, received {len(raw_timestamps)} raw stamps and {state!r}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
