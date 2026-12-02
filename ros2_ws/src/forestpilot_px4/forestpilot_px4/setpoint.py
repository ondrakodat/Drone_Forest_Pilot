"""Translate a single validated state in an aligned ENU frame to PX4 NED."""

from math import atan2, isfinite, pi, remainder

from px4_msgs.msg import TrajectorySetpoint

from forestpilot_health.relay import is_unit_quaternion


def ned_vector(vector):
    return [vector.y, vector.x, -vector.z]


def ned_yaw(orientation):
    q = orientation
    if not is_unit_quaternion(q):
        raise ValueError("point requires a unit orientation")
    yaw_sin = 2 * (q.w * q.z + q.x * q.y)
    yaw_cos = 1 - 2 * (q.y * q.y + q.z * q.z)
    if abs(yaw_sin) + abs(yaw_cos) < 1e-8:
        raise ValueError("the vehicle forward axis has no defined heading")
    return remainder(pi / 2 - atan2(yaw_sin, yaw_cos), 2 * pi)


def to_setpoint(point, timestamp_us):
    """Build a PX4 message for inspection and tests."""
    if not isinstance(timestamp_us, int) or not 0 < timestamp_us < 2**64:
        raise ValueError("PX4 timestamp must be a positive uint64 in microseconds")

    position = ned_vector(point.pose.position)
    velocity = ned_vector(point.linear_velocity)
    acceleration = ned_vector(point.linear_acceleration)
    if not all(isfinite(value) and abs(value) <= 3.402823466e38 for value in position + velocity + acceleration):
        raise ValueError("point contains values outside PX4 float32 range")

    return TrajectorySetpoint(
        timestamp=timestamp_us,
        position=position,
        velocity=velocity,
        acceleration=acceleration,
        yaw=ned_yaw(point.pose.orientation),
        jerk=[float("nan")] * 3,
        yawspeed=float("nan"),
    )
