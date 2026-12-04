from unittest.mock import Mock

import pytest
import rclpy
from rclpy.time import Time

from forestpilot_interfaces.msg import InputStatus, SafetyStatus
from forestpilot_safety.supervisor import Report, SafetySupervisor, input_faults


def test_reports_expire_without_a_producer_and_stale_samples_are_rejected():
    required = ["imu", "localization"]
    good = InputStatus(input_name="imu", state=InputStatus.VALID)
    good.last_valid_stamp.nanosec = 101
    reports = {"imu": Report(good, 110)}
    assert list(input_faults(required, reports, 120, 120, 40, 50)) == ["localization"]
    assert list(input_faults(required, reports, 120, 151, 40, 50)) == required
    assert list(input_faults(required, reports, 152, 120, 40, 50)) == required


def test_mismatched_and_explicitly_invalid_reports_fail_closed():
    status = InputStatus(input_name="unrelated", state=InputStatus.VALID)
    status.last_valid_stamp.nanosec = 100
    reports = {"imu": Report(status, 100)}
    assert input_faults(["imu"], reports, 101, 101, 40, 50)
    status.input_name = "imu"
    assert not input_faults(["imu"], reports, 101, 101, 40, 50)
    status.state = InputStatus.INVALID
    assert input_faults(["imu"], reports, 101, 101, 40, 50)


@pytest.fixture
def navigation_supervisor(monkeypatch):
    rclpy.init(args=["--ros-args", "-r", "__ns:=/forestpilot_supervisor_test"])
    supervisor = SafetySupervisor()
    try:
        clock = {"ros": 5_000_000_000, "steady": 8_000_000_000}
        monkeypatch.setattr(supervisor.get_clock(), "now", lambda: Time(nanoseconds=clock["ros"]))
        monkeypatch.setattr(supervisor.steady, "now", lambda: Time(nanoseconds=clock["steady"]))
        supervisor.required = ["depth"]
        supervisor.guard = Mock(frame="odom")
        supervisor.guard.check.side_effect = lambda now, steady, faults: (
            SafetyStatus.DEGRADED if faults else SafetyStatus.NORMAL, faults, None, None, None, False,
        )
        supervisor.status = Mock()
        yield supervisor, clock
    finally:
        supervisor.destroy_node()
        rclpy.shutdown()


def depth_report(nanoseconds, state=InputStatus.VALID):
    stamp = Time(nanoseconds=nanoseconds).to_msg()
    report = InputStatus(input_name="depth", state=state, last_valid_stamp=stamp)
    report.header.stamp = stamp
    return report


def test_early_depth_health_keeps_the_previous_permission_deadline(navigation_supervisor):
    supervisor, clock = navigation_supervisor
    receive = supervisor.receiver("depth")
    receive(depth_report(clock["ros"]))
    supervisor.check()
    initial_deadline = supervisor.guard.publish.call_args.args[-1]
    assert initial_deadline == clock["ros"] + supervisor.report_timeout

    next_stamp = clock["ros"] + 20_000_000
    clock["steady"] += 10_000_000
    receive(depth_report(next_stamp))
    supervisor.check()
    assert supervisor.status.publish.call_args.args[0].inputs_healthy
    assert supervisor.guard.publish.call_args.args[-1] == initial_deadline - 10_000_000

    clock["ros"] = next_stamp
    clock["steady"] += 10_000_000
    supervisor.check()
    assert supervisor.status.publish.call_args.args[0].inputs_healthy
    assert supervisor.guard.publish.call_args.args[-1] == initial_deadline + 10_000_000


def test_early_depth_health_cannot_extend_an_expired_report(navigation_supervisor):
    supervisor, clock = navigation_supervisor
    receive = supervisor.receiver("depth")
    receive(depth_report(clock["ros"]))
    clock["steady"] += supervisor.report_timeout + 1
    receive(depth_report(clock["ros"] + 20_000_000))
    supervisor.check()
    status = supervisor.status.publish.call_args.args[0]
    assert status.unhealthy_inputs == ["depth"]
    assert status.detail == "depth: health report receipt timed out"
    assert supervisor.guard.publish.call_args.args[-1] == 0


@pytest.mark.parametrize(("offset", "state", "reason"), [
    (20_000_000, InputStatus.INVALID, "input reported unhealthy"),
    (51_000_000, InputStatus.VALID, "health report timestamp is ahead of the ROS clock"),
])
def test_unhealthy_or_far_future_report_cancels_pending_depth_health(navigation_supervisor, offset, state, reason):
    supervisor, clock = navigation_supervisor
    receive = supervisor.receiver("depth")
    receive(depth_report(clock["ros"]))
    receive(depth_report(clock["ros"] + 10_000_000))
    rejected = depth_report(clock["ros"] + offset, state)
    receive(rejected)
    supervisor.check()
    assert supervisor.status.publish.call_args.args[0].detail == f"depth: {reason}"
    assert supervisor.guard.publish.call_args.args[-1] == 0

    clock["ros"] += 10_000_000
    supervisor.check()
    assert supervisor.reports["depth"].status == rejected
    assert supervisor.status.publish.call_args.args[0].unhealthy_inputs == ["depth"]


def test_clock_reset_discards_pending_depth_health(navigation_supervisor):
    supervisor, clock = navigation_supervisor
    receive = supervisor.receiver("depth")
    receive(depth_report(clock["ros"]))
    receive(depth_report(clock["ros"] + 20_000_000))
    supervisor.on_clock_reset(None)
    clock["ros"] += 20_000_000
    supervisor.check()
    assert not supervisor.reports
    assert not supervisor.pending_reports
    assert supervisor.status.publish.call_args.args[0].unhealthy_inputs == ["depth"]
