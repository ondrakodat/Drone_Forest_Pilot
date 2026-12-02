"""Report prerequisite health and supervise navigation independently of planning."""

import re
from dataclasses import dataclass

from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node

from forestpilot_health.relay import SECOND_NS, run_node, seconds_parameter, stamp_ns
from forestpilot_interfaces.msg import InputStatus, SafetyEvent, SafetyStatus
from forestpilot_safety.navigation import NavigationGuard


@dataclass(frozen=True)
class Report:
    status: InputStatus
    received: int


def input_faults(required, reports, ros_now, steady_now, report_timeout, sample_timeout, *, check_stamp=False):
    faults = {}
    for name in required:
        report = reports.get(name)
        if report is None or steady_now - report.received > report_timeout:
            faults[name] = "health report missing or expired"
            continue

        status = report.status
        report_stamp = stamp_ns(status.header.stamp)
        sample_stamp = stamp_ns(status.last_valid_stamp)
        sample_age = ros_now - sample_stamp
        if status.input_name != name or status.state != InputStatus.VALID:
            faults[name] = status.detail or "input reported unhealthy"
        elif check_stamp and not (0 < report_stamp <= ros_now <= report_stamp + report_timeout):
            faults[name] = "health report stamp missing or outside freshness window"
        elif sample_stamp <= 0 or not -50_000_000 <= sample_age <= sample_timeout:
            faults[name] = "acquisition stamp missing or outside freshness window"
    return faults


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__("safety_supervisor")
        self.required = list(self.declare_parameter("required_inputs", ["imu", "localization"]).value)
        navigation = self.declare_parameter("enforce_navigation", False).value
        if navigation:
            additional = self.declare_parameter("navigation_inputs", ["depth"]).value
            self.required.extend(additional)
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
        self.last_ros_now = 0
        self.clock_reset_pending = False
        self.clock_reset = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.on_clock_reset,
        )
        self.status = self.create_publisher(SafetyStatus, "safety/status", 5)
        self.events = self.create_publisher(SafetyEvent, "safety/events", 5)
        self.guard = NavigationGuard(self) if navigation else None
        for name in self.required:
            self.create_subscription(InputStatus, "health/" + name, self.receiver(name), 5)
        self.create_timer(period, self.check, clock=self.steady)

    def on_clock_reset(self, _):
        self.clock_reset_pending = True

    def receiver(self, name):
        def receive(msg):
            self.reports[name] = Report(msg, self.steady.now().nanoseconds)

        return receive

    def check(self):
        now = self.get_clock().now()
        steady_now = self.steady.now().nanoseconds
        if self.clock_reset_pending or now.nanoseconds < self.last_ros_now:
            self.clock_reset_pending = False
            self.reports.clear()
            if self.guard is not None:
                self.guard.reset_epoch()
        self.last_ros_now = now.nanoseconds
        faults = input_faults(
            self.required, self.reports, now.nanoseconds, steady_now,
            self.report_timeout, self.sample_timeout, check_stamp=self.guard is not None,
        )
        inputs_healthy = not faults
        if self.guard is None:
            state = SafetyStatus.DEGRADED if faults else SafetyStatus.NORMAL
        else:
            state, faults, candidate, proof, vehicle, active = self.guard.check(now.nanoseconds, steady_now, faults)
        detail = ", ".join(f"{name}: {reason}" for name, reason in faults.items())
        if self.last_state != state or self.last_faults != faults:
            if faults:
                self.get_logger().warning(detail, throttle_duration_sec=1.0)
            else:
                self.get_logger().info(f"safety state {state}: all configured checks healthy")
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
            inputs_healthy=inputs_healthy,
            unhealthy_inputs=list(faults),
            detail=detail,
        )
        msg.header.stamp = now.to_msg()
        if self.guard is not None:
            msg.header.frame_id = self.guard.frame
        self.status.publish(msg)
        if self.guard is not None:
            deadline = 0
            if inputs_healthy:
                deadline = min(min(
                    stamp_ns(report.status.header.stamp) + self.report_timeout,
                    stamp_ns(report.status.last_valid_stamp) + self.sample_timeout,
                    now.nanoseconds + report.received + self.report_timeout - steady_now,
                ) for report in self.reports.values())
            self.guard.publish(msg, candidate, proof, vehicle, active, steady_now, deadline)


def main(args=None):
    run_node(SafetySupervisor, args)
