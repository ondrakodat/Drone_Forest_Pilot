from forestpilot_health.relay import InputMonitor
from forestpilot_interfaces.msg import InputStatus


def test_startup_fault_expiry_and_recovery_with_paused_ros_clock():
    monitor = InputMonitor(100, 10)
    assert monitor.state == InputStatus.MISSING
    assert not monitor.observe(5, 0, 999, "")
    assert not monitor.observe(80, 90, 1000, "invalid sample")
    assert monitor.state == InputStatus.INVALID
    assert monitor.observe(90, 100, 1010, "")
    assert monitor.state == InputStatus.VALID
    monitor.check_age(100, 1111)
    assert monitor.state == InputStatus.STALE
    assert monitor.observe(100, 110, 1120, "")
    assert monitor.state == InputStatus.VALID


def test_replayed_future_and_pre_reset_inputs_are_rejected():
    monitor = InputMonitor(100, 10)
    assert monitor.observe(100, 100, 1000, "")
    assert not monitor.observe(100, 101, 1001, "")
    assert not monitor.observe(115, 101, 1002, "")
    monitor.check_age(20, 1003)
    assert monitor.state == InputStatus.MISSING
    assert not monitor.observe(100, 20, 1004, "")
    assert monitor.observe(21, 21, 1005, "")
