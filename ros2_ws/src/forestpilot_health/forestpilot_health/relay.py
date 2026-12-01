"""Timestamp validation and watchdogs for normalized sensor and pose streams."""

from dataclasses import dataclass
from math import isfinite

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from forestpilot_interfaces.msg import InputStatus

SECOND_NS = 1_000_000_000


def stamp_ns(stamp):
    if not 0 <= stamp.nanosec < SECOND_NS:
        return 0
    return stamp.sec * SECOND_NS + stamp.nanosec


def is_unit_quaternion(quaternion):
    return abs(sum(value * value for value in (
        quaternion.x, quaternion.y, quaternion.z, quaternion.w
    )) - 1.0) <= 0.02


def seconds_parameter(node, name, default, *, allow_zero=False):
    value = node.declare_parameter(name, default).value
    if not isfinite(value) or value < 0 or (not allow_zero and value == 0):
        raise ValueError(f"{name} must be finite and {'nonnegative' if allow_zero else 'positive'}")
    return value


@dataclass
class InputMonitor:
    max_age_ns: int
    future_tolerance_ns: int
    state: int = InputStatus.MISSING
    detail: str = "waiting for input"
    last_stamp: int = 0
    received_at: int = 0
    last_ros_now: int = 0

    def check_age(self, ros_now, steady_now):
        if ros_now < self.last_ros_now:
            self.state = InputStatus.MISSING
            self.detail = "ROS clock reset"
            self.last_stamp = 0
            self.received_at = 0
        self.last_ros_now = ros_now
        if self.state == InputStatus.VALID and (
            ros_now - self.last_stamp > self.max_age_ns
            or steady_now - self.received_at > self.max_age_ns
        ):
            self.state = InputStatus.STALE
            self.detail = "input expired"

    def observe(self, sample_stamp, ros_now, steady_now, error):
        self.check_age(ros_now, steady_now)
        if ros_now <= 0:
            error = "ROS clock is not initialized"
        elif sample_stamp <= 0:
            error = "missing or invalid acquisition stamp"
        elif not -self.future_tolerance_ns <= ros_now - sample_stamp <= self.max_age_ns:
            error = "acquisition stamp outside freshness window"
        elif sample_stamp <= self.last_stamp:
            error = "acquisition stamp did not increase"
        if error:
            self.state = InputStatus.INVALID
            self.detail = error
            return False
        self.state = InputStatus.VALID
        self.detail = ""
        self.last_stamp = sample_stamp
        self.received_at = steady_now
        return True


class InputRelay(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        self.max_age = round(seconds_parameter(self, "max_age_sec", 0.5) * SECOND_NS)
        self.future_tolerance = round(seconds_parameter(
            self, "future_tolerance_sec", 0.05, allow_zero=True
        ) * SECOND_NS)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.reporters = []
        period = seconds_parameter(self, "report_period_sec", 0.1)
        self.create_timer(period, self.report, clock=self.steady)

    def add_monitor(self, name):
        monitor = InputMonitor(self.max_age, self.future_tolerance)
        status = self.create_publisher(InputStatus, "health/" + name, 5)
        last_status = None

        def publish(force=False):
            nonlocal last_status
            ros_now = self.get_clock().now()
            monitor.check_age(ros_now.nanoseconds, self.steady.now().nanoseconds)
            if monitor.state != last_status:
                logger = self.get_logger()
                if monitor.state == InputStatus.VALID:
                    logger.info(f"{name}: input valid")
                else:
                    logger.warning(f"{name}: {monitor.detail}")
            if force or monitor.state != last_status:
                report = InputStatus(input_name=name, state=monitor.state, detail=monitor.detail)
                report.header.stamp = ros_now.to_msg()
                report.last_valid_stamp.sec, report.last_valid_stamp.nanosec = divmod(
                    monitor.last_stamp, SECOND_NS
                )
                status.publish(report)
                last_status = monitor.state

        def observe(stamp, error, on_accept=None):
            if monitor.observe(
                stamp_ns(stamp),
                self.get_clock().now().nanoseconds,
                self.steady.now().nanoseconds,
                error,
            ) and on_accept:
                on_accept()
            publish()

        self.reporters.append(publish)
        return observe

    def add_input(self, name, message_type, input_topic, output_topic, validate, on_accept=None):
        observe = self.add_monitor(name)
        output = self.create_publisher(message_type, output_topic, qos_profile_sensor_data)

        def receive(msg):
            def forward():
                output.publish(msg)
                if on_accept:
                    on_accept(msg)

            observe(msg.header.stamp, validate(msg), forward)

        self.create_subscription(message_type, input_topic, receive, qos_profile_sensor_data)

    def report(self):
        for publish in self.reporters:
            publish(force=True)


def run_node(node_type, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = node_type()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
