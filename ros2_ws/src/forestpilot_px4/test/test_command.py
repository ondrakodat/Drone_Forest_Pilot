from math import isnan, pi

import pytest
from geometry_msgs.msg import Point, Quaternion
from nav_msgs.msg import Odometry
from px4_msgs.msg import BatteryStatus, VehicleLocalPosition

from forestpilot_interfaces.msg import NavigationPermission, TrajectoryCandidate, TrajectoryPoint
from forestpilot_px4.command import Alignment, Receipt, fresh_lease, timed_position
from forestpilot_px4.telemetry import normalize_battery


def test_alignment_translates_vertical_origin_and_rotates_heading():
    odom = Odometry()
    odom.pose.pose.position = Point(x=1.0, y=2.0, z=3.0)
    local = VehicleLocalPosition(x=6.0, y=4.0, z=-2.0, heading=0.0, xy_reset_counter=3)
    alignment = Alignment.establish(odom, local)
    assert alignment.heading == pytest.approx(-pi / 2)
    assert alignment.consistent(odom, local, 0.1, 0.1)
    candidate = TrajectoryCandidate(points=[TrajectoryPoint(), TrajectoryPoint()])
    candidate.header.stamp.sec = 1
    candidate.points[0].pose.position = odom.pose.pose.position
    candidate.points[1].pose.position = Point(x=2.0, y=2.0, z=3.0)
    candidate.points[1].pose.orientation = Quaternion(w=-1.0)
    setpoint = timed_position(candidate, (0, 1_000_000_000), 1_500_000_000, alignment, 1_500_000)
    assert list(setpoint.position) == pytest.approx([6.5, 4.0, -2.0])
    assert setpoint.yaw == pytest.approx(0.0, abs=1e-6)
    with pytest.raises(ValueError, match="execution window"):
        timed_position(candidate, (0, 1_000_000_000), 2_000_000_000, alignment, 2_000_000)
    local.xy_reset_counter = 4
    assert not alignment.consistent(odom, local, 0.1, 0.1)


def test_lease_requires_exact_identity_frame_and_two_fresh_clocks():
    candidate = TrajectoryCandidate(trajectory_id=10, map_revision=17)
    candidate.header.frame_id = "odom"
    candidate.expires_at.sec = 2
    lease = NavigationPermission(trajectory_id=10, map_revision=17, granted=True)
    lease.header.frame_id = "odom"
    lease.header.stamp.sec = 1
    lease.expires_at.sec, lease.expires_at.nanosec = 1, 200_000_000
    received = Receipt(lease, 1_000_000_000)
    now = 1_100_000_000
    limit = 250_000_000
    assert fresh_lease(received, candidate, now, now, limit)
    assert not fresh_lease(received, candidate, now, now + limit, limit)
    assert not fresh_lease(received, candidate, now + limit, now, limit)
    lease.map_revision = 18
    assert not fresh_lease(received, candidate, now, now, limit)
    lease.map_revision, lease.header.frame_id = 17, "other"
    assert not fresh_lease(received, candidate, now, now, limit)
    lease.header.frame_id, lease.granted = "odom", False
    assert not fresh_lease(received, candidate, now, now, limit)


def test_battery_reports_only_valid_fractions():
    message = BatteryStatus(connected=True, remaining=0.5, voltage_v=12.1)
    output = normalize_battery(message)
    assert output.present and output.percentage == 0.5 and output.voltage == pytest.approx(12.1)
    message.remaining = -1.0
    assert isnan(normalize_battery(message).percentage)
    message.connected = False
    assert not normalize_battery(message).present
