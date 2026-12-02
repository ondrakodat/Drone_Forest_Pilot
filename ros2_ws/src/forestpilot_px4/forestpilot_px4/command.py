"""Frame alignment, interpolation and lease checks for the SITL adapter."""

from bisect import bisect_right
from dataclasses import dataclass
from math import cos, dist, hypot, isfinite, pi, remainder, sin

from geometry_msgs.msg import Point, Quaternion

from forestpilot_health.relay import stamp_ns
from forestpilot_interfaces.msg import TrajectoryPoint
from forestpilot_px4.setpoint import ned_vector, ned_yaw, to_setpoint


@dataclass(frozen=True)
class Receipt:
    value: object
    at: int


def versioned(topic, message):
    version = getattr(message, "MESSAGE_VERSION", 0)
    return f"{topic}_v{version}" if version else topic


def wrap(angle):
    return remainder(angle, 2 * pi)


def rotate_ned(vector, angle):
    north, east, down = vector
    return cos(angle) * north - sin(angle) * east, sin(angle) * north + cos(angle) * east, down


def resets(local):
    return local.xy_reset_counter, local.z_reset_counter, local.heading_reset_counter


@dataclass(frozen=True)
class Alignment:
    heading: float
    translation: tuple
    reset_counters: tuple

    @classmethod
    def establish(cls, odometry, local):
        body = odometry.twist.twist.linear
        if max(hypot(body.x, body.y, body.z), hypot(local.vx, local.vy, local.vz)) > 0.25:
            raise ValueError("wait for a stationary Hold before establishing frame alignment")
        pose = odometry.pose.pose
        heading = wrap(local.heading - ned_yaw(pose.orientation))
        rotated = rotate_ned(ned_vector(pose.position), heading)
        translation = tuple(a - b for a, b in zip((local.x, local.y, local.z), rotated))
        return cls(heading, translation, resets(local))

    def transform(self, position):
        return tuple(a + b for a, b in zip(rotate_ned(position, self.heading), self.translation))

    def consistent(self, odometry, local, position_tolerance, heading_tolerance):
        pose = odometry.pose.pose
        return (
            self.reset_counters == resets(local)
            and dist(self.transform(ned_vector(pose.position)), (local.x, local.y, local.z)) <= position_tolerance
            and abs(wrap(ned_yaw(pose.orientation) + self.heading - local.heading)) <= heading_tolerance
        )


def fresh_lease(lease, candidate, now, steady_now, max_age):
    if lease is None or candidate is None:
        return False
    msg = lease.value
    start = stamp_ns(msg.header.stamp)
    end = stamp_ns(msg.expires_at)
    return (
        msg.granted and msg.trajectory_id != 0 and msg.trajectory_id == candidate.trajectory_id
        and msg.map_revision == candidate.map_revision and msg.header.frame_id == candidate.header.frame_id
        and 0 < start <= now < end <= start + max_age and 0 <= steady_now - lease.at < max_age
        and end <= stamp_ns(candidate.expires_at)
    )


def timed_position(candidate, offsets, now, alignment, timestamp_us):
    """Interpolate along a cleared segment and publish position and heading only."""
    elapsed = now - stamp_ns(candidate.header.stamp)
    index = bisect_right(offsets, elapsed)
    if not 0 < index < len(offsets):
        raise ValueError("trajectory execution window has ended or has not started")
    first, second = candidate.points[index - 1:index + 1]
    fraction = (elapsed - offsets[index - 1]) / (offsets[index] - offsets[index - 1])
    start, finish = first.pose.position, second.pose.position
    point = TrajectoryPoint()
    point.pose.position = Point(
        x=start.x + fraction * (finish.x - start.x),
        y=start.y + fraction * (finish.y - start.y),
        z=start.z + fraction * (finish.z - start.z),
    )
    a, b = ned_yaw(first.pose.orientation), ned_yaw(second.pose.orientation)
    yaw_enu = pi / 2 - (a + fraction * wrap(b - a))
    point.pose.orientation = Quaternion(z=sin(yaw_enu / 2), w=cos(yaw_enu / 2))
    setpoint = to_setpoint(point, timestamp_us)
    position = alignment.transform(setpoint.position)
    if not all(isfinite(value) and abs(value) <= 3.402823466e38 for value in position):
        raise ValueError("aligned position cannot be represented in PX4")
    setpoint.position = position
    setpoint.yaw = wrap(setpoint.yaw + alignment.heading)
    setpoint.velocity = [float("nan")] * 3
    setpoint.acceleration = [float("nan")] * 3
    return setpoint
