import math

import pytest
from px4_msgs.msg import BatteryStatus, VehicleStatus

from forestpilot_interfaces.msg import TrajectoryPoint, VehicleState
from forestpilot_px4.setpoint import to_setpoint
from forestpilot_px4.telemetry import STATUS_TOPIC, StatusTracker, normalize_battery


def test_status_is_versioned_normalized_and_expires_on_repeat_or_silence():
    assert STATUS_TOPIC == "/fmu/out/vehicle_status_v4"
    tracker = StatusTracker(10)
    assert not tracker.current(1).connected
    status = VehicleStatus(
        timestamp=23,
        arming_state=VehicleStatus.ARMING_STATE_ARMED,
        nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LOITER,
        failsafe=True,
    )
    tracker.observe(status, 2)
    assert tracker.current(2).connected
    assert tracker.current(2).armed
    assert tracker.current(2).failsafe
    assert tracker.current(2).mode == VehicleState.MODE_HOLD
    tracker.observe(status, 10)
    assert not tracker.current(13).connected
    status.timestamp = 1
    tracker.observe(status, 13)
    assert tracker.current(13).connected


def test_setpoint_converts_position_and_heading_from_aligned_enu():
    point = TrajectoryPoint()
    point.pose.position.x, point.pose.position.y, point.pose.position.z = 7.0, 3.0, 2.0
    point.linear_velocity.x = 1.0
    result = to_setpoint(point, 1000)
    assert list(result.position) == [3.0, 7.0, -2.0]
    assert list(result.velocity) == [0.0, 1.0, 0.0]
    assert result.yaw == pytest.approx(math.pi / 2)
    assert math.isnan(result.yawspeed)
    with pytest.raises(ValueError):
        to_setpoint(point, 0)
    point.pose.position.x = float("inf")
    with pytest.raises(ValueError):
        to_setpoint(point, 1000)


def test_battery_reports_only_valid_fractions():
    message = BatteryStatus(connected=True, remaining=0.5, voltage_v=12.1)
    output = normalize_battery(message)
    assert output.present and output.percentage == 0.5 and output.voltage == pytest.approx(12.1)
    message.remaining = -1.0
    assert math.isnan(normalize_battery(message).percentage)
    message.connected = False
    assert not normalize_battery(message).present
