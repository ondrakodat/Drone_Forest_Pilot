"""Normalize PX4 status and expire the state when PX4 stops reporting."""

from dataclasses import dataclass
from math import isfinite

from px4_msgs.msg import BatteryStatus, VehicleStatus
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

from forestpilot_health.relay import SECOND_NS, run_node, seconds_parameter
from forestpilot_interfaces.msg import VehicleState


MODE = {
    VehicleStatus.NAVIGATION_STATE_MANUAL: VehicleState.MODE_MANUAL,
    VehicleStatus.NAVIGATION_STATE_ALTCTL: VehicleState.MODE_MANUAL,
    VehicleStatus.NAVIGATION_STATE_POSCTL: VehicleState.MODE_MANUAL,
    VehicleStatus.NAVIGATION_STATE_POSITION_SLOW: VehicleState.MODE_MANUAL,
    VehicleStatus.NAVIGATION_STATE_ACRO: VehicleState.MODE_MANUAL,
    VehicleStatus.NAVIGATION_STATE_STAB: VehicleState.MODE_MANUAL,
    VehicleStatus.NAVIGATION_STATE_AUTO_LOITER: VehicleState.MODE_HOLD,
    VehicleStatus.NAVIGATION_STATE_OFFBOARD: VehicleState.MODE_OFFBOARD,
    VehicleStatus.NAVIGATION_STATE_AUTO_LAND: VehicleState.MODE_LAND,
    VehicleStatus.NAVIGATION_STATE_AUTO_PRECLAND: VehicleState.MODE_LAND,
    VehicleStatus.NAVIGATION_STATE_AUTO_RTL: VehicleState.MODE_RETURN,
}


def versioned(topic, message):
    version = message.MESSAGE_VERSION
    return f"{topic}_v{version}" if version else topic


STATUS_TOPIC = versioned("/fmu/out/vehicle_status", VehicleStatus)
BATTERY_TOPIC = versioned("/fmu/out/battery_status", BatteryStatus)


def normalize_battery(msg):
    remaining = msg.remaining
    return BatteryState(
        present=msg.connected,
        percentage=remaining if msg.connected and isfinite(remaining) and 0 <= remaining <= 1 else float("nan"),
        voltage=msg.voltage_v if isfinite(msg.voltage_v) and msg.voltage_v > 0 else float("nan"),
    )


@dataclass
class StatusTracker:
    timeout_ns: int
    status: VehicleStatus | None = None
    received: int = 0

    def current(self, steady_now):
        if self.status is None or steady_now - self.received > self.timeout_ns:
            return VehicleState()
        return VehicleState(
            connected=True,
            armed=self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED,
            failsafe=self.status.failsafe,
            mode=MODE.get(self.status.nav_state, VehicleState.MODE_OTHER),
        )

    def observe(self, status, steady_now):
        if status.timestamp == 0 or status.arming_state not in (
            VehicleStatus.ARMING_STATE_ARMED, VehicleStatus.ARMING_STATE_DISARMED
        ):
            return
        if (
            self.status is not None
            and steady_now - self.received <= self.timeout_ns
            and status.timestamp <= self.status.timestamp
        ):
            return
        self.status = status
        self.received = steady_now


class Px4Telemetry(Node):
    def __init__(self):
        super().__init__("px4_telemetry")
        timeout = seconds_parameter(self, "telemetry_timeout_sec", 1.0)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.tracker = StatusTracker(round(timeout * SECOND_NS))
        self.connected = None
        topic = self.declare_parameter("status_topic", STATUS_TOPIC).value
        self.output = self.create_publisher(VehicleState, "vehicle/state", 5)
        self.battery = self.create_publisher(BatteryState, "vehicle/battery", qos_profile_sensor_data)
        self.battery_stamp, self.battery_at = 0, 0
        battery_topic = self.declare_parameter("battery_topic", BATTERY_TOPIC).value
        self.create_subscription(VehicleStatus, topic, self.receive, qos_profile_sensor_data)
        self.create_subscription(BatteryStatus, battery_topic, self.receive_battery, qos_profile_sensor_data)
        self.create_timer(0.1, self.publish_state, clock=self.steady)
        self.get_logger().info(f"listening for PX4 status on {topic}")

    def receive(self, msg):
        self.tracker.observe(msg, self.steady.now().nanoseconds)

    def receive_battery(self, message):
        now = self.steady.now().nanoseconds
        if not message.timestamp or (
            message.timestamp <= self.battery_stamp and now - self.battery_at <= self.tracker.timeout_ns
        ):
            return
        self.battery_stamp, self.battery_at = message.timestamp, now
        output = normalize_battery(message)
        output.header.stamp = self.get_clock().now().to_msg()
        self.battery.publish(output)

    def publish_state(self):
        state = self.tracker.current(self.steady.now().nanoseconds)
        state.header.stamp = self.get_clock().now().to_msg()
        if self.connected != state.connected:
            if state.connected:
                self.get_logger().info("receiving PX4 vehicle status")
            else:
                self.get_logger().warning("PX4 vehicle status unavailable")
            self.connected = state.connected
        self.output.publish(state)


def main(args=None):
    run_node(Px4Telemetry, args)
