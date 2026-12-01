"""Check required input freshness independently of producers and planning."""

import re
from dataclasses import dataclass

from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from forestpilot_health.relay import SECOND_NS, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import InputStatus, SafetyEvent, SafetyStatus


@dataclass(frozen=True)
class Report:
    status: InputStatus
    received: int


def input_faults(required, reports, ros_now, steady_now, report_timeout, sample_timeout):
    faults = {}
    for name in required:
        report = reports.get(name)
        if report is None or steady_now - report.received > report_timeout:
            faults[name] = "health report missing or expired"
            continue

        status = report.status
        sample_stamp = stamp_ns(status.last_valid_stamp)
        sample_age = ros_now - sample_stamp
        if status.input_name != name or status.state != InputStatus.VALID:
            faults[name] = status.detail or "input reported unhealthy"
        elif sample_stamp <= 0 or not -50_000_000 <= sample_age <= sample_timeout:
            faults[name] = "acquisition stamp missing or outside freshness window"
    return faults


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__("safety_supervisor")
        self.required = self.declare_parameter("required_inputs", ["imu", "localization"]).value
        if not self.required or len(set(self.required)) != len(self.required) or any(
            re.fullmatch(r"[a-z][a-z0-9_]*", name) is None for name in self.required
        ):
            raise ValueError("required_inputs must contain unique nonempty ROS input names")
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.report_timeout = round(seconds_parameter(self, "report_timeout_sec", 0.4) * SECOND_NS)
        self.sample_timeout = round(seconds_parameter(self, "sample_timeout_sec", 0.5) * SECOND_NS)
        period = seconds_parameter(self, "report_period_sec", 0.1)
        self.reports = {}
        self.last_faults = None
        self.last_state = SafetyStatus.UNKNOWN
        self.last_ros_now = self.get_clock().now().nanoseconds
        self.status = self.create_publisher(SafetyStatus, "safety/status", 5)
        self.events = self.create_publisher(SafetyEvent, "safety/events", 5)
        for name in self.required:
            self.create_subscription(InputStatus, "health/" + name, self.receiver(name), 5)
        self.create_timer(period, self.check, clock=self.steady)

    def receiver(self, name):
        def receive(msg):
            self.reports[name] = Report(msg, self.steady.now().nanoseconds)

        return receive

    def check(self):
        now = self.get_clock().now()
        if now.nanoseconds < self.last_ros_now:
            self.reports.clear()
        self.last_ros_now = now.nanoseconds
        faults = input_faults(
            self.required, self.reports, now.nanoseconds, self.steady.now().nanoseconds,
            self.report_timeout, self.sample_timeout,
        )
        detail = ", ".join(f"{name}: {reason}" for name, reason in faults.items())
        state = SafetyStatus.DEGRADED if faults else SafetyStatus.NORMAL
        if self.last_faults != faults:
            if faults:
                self.get_logger().warning(detail)
            else:
                self.get_logger().info("all configured safety inputs are healthy")
            event = SafetyEvent(
                previous_state=self.last_state,
                current_state=state,
                unhealthy_inputs=list(faults),
                detail=detail,
            )
            event.header.stamp = now.to_msg()
            self.events.publish(event)
            self.last_faults = faults
            self.last_state = state
        msg = SafetyStatus(
            state=state,
            inputs_healthy=not faults,
            unhealthy_inputs=list(faults),
            detail=detail,
        )
        msg.header.stamp = now.to_msg()
        self.status.publish(msg)


def main(args=None):
    run_node(SafetySupervisor, args)
