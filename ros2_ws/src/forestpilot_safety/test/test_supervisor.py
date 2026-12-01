from forestpilot_interfaces.msg import InputStatus
from forestpilot_safety.supervisor import Report, input_faults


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
