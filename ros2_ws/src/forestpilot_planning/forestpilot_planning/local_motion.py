"""Generate bounded, time-parameterized motion along observed-free segments."""

from dataclasses import dataclass
from math import acos, asin, ceil, dist, hypot, isfinite, sin, sqrt

from forestpilot_health.relay import SECOND_NS, stamp_ns
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import swept_clearance

ORIGIN = (0.0, 0.0, 0.0)
PEAK_SPEED = 1.875
PEAK_ACCELERATION = 10 / sqrt(3)


@dataclass(frozen=True)
class MotionLimits:
    horizon_m: float = 3.0
    max_speed_mps: float = 1.0
    max_acceleration_mps2: float = 0.8
    max_angular_speed_radps: float = 0.8
    sample_period_sec: float = 0.15
    max_path_points: int = 128

    def __post_init__(self):
        bounds = (self.horizon_m, self.max_speed_mps, self.max_acceleration_mps2,
                  self.max_angular_speed_radps, self.sample_period_sec)
        if not all(isfinite(value) and value > 0 for value in bounds):
            raise ValueError("motion limits must be finite and positive")
        if not 1e-6 <= self.sample_period_sec <= 1.0 or not 2 <= self.max_path_points <= 512:
            raise ValueError("sample period must be 1 microsecond to 1 second, with 2 to 512 points")


@dataclass(frozen=True)
class Sample:
    elapsed_ns: int
    position: tuple
    orientation: tuple
    velocity: tuple
    acceleration: tuple


def stationary_windows(samples, priming_ns, settle_ns, max_points):
    """Reserve stationary time for entry and for independent successor admission."""
    if len(samples) + bool(priming_ns) + bool(settle_ns) > max_points:
        raise ValueError("stationary windows exceed the local sample budget")
    timed = list(samples)
    if priming_ns:
        stop = next((index for index, point in enumerate(timed)
                     if point.velocity == ORIGIN and point.acceleration == ORIGIN), len(timed))
        if stop >= len(timed) - 1:
            raise ValueError("entry priming requires a stationary point before the approach")
        rest = timed[stop]
        timed = [*timed[:stop + 1], Sample(rest.elapsed_ns + priming_ns, rest.position, rest.orientation, ORIGIN, ORIGIN),
                 *(Sample(point.elapsed_ns + priming_ns, point.position, point.orientation, point.velocity,
                          point.acceleration) for point in timed[stop + 1:])]
    final = timed[-1]
    if settle_ns:
        timed.append(Sample(final.elapsed_ns + settle_ns, final.position, final.orientation, ORIGIN, ORIGIN))
    return timed, final.elapsed_ns


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return y * k - z * j, z * i - x * k, x * j - y * i


def rotate(vector, orientation):
    imaginary, real = orientation[:3], orientation[3]
    perpendicular = cross(imaginary, vector)
    correction = cross(imaginary, tuple(c + real * v for c, v in zip(perpendicular, vector)))
    return tuple(v + 2 * c for v, c in zip(vector, correction))


def unit(rotation):
    length = hypot(*rotation)
    return tuple(value / length for value in rotation)


def checked_duration(seconds, slots, interval):
    if not isfinite(seconds) or seconds > slots * interval / SECOND_NS:
        raise ValueError("motion duration exceeds the local sample budget")
    return max(1, ceil(seconds * SECOND_NS))


def offsets(duration, interval):
    return (*range(0, duration, interval), duration)


def brake(position, orientation, velocity, limits):
    """Keep the measured initial velocity and taper it to rest on a straight segment."""
    speed = hypot(*velocity)
    if not isfinite(speed) or speed > limits.max_speed_mps:
        raise ValueError("current speed exceeds the local planning limit")
    if speed == 0:
        return (Sample(0, position, orientation, ORIGIN, ORIGIN),)
    interval = round(limits.sample_period_sec * SECOND_NS)
    duration = checked_duration(2 * (speed / limits.max_acceleration_mps2), limits.max_path_points - 2, interval)
    seconds = duration / SECOND_NS
    if speed * (seconds / 3) >= limits.horizon_m:
        raise ValueError("stopping distance exceeds the local planning region")
    samples = []
    for elapsed in offsets(duration, interval):
        u = elapsed / duration
        travel_time = seconds * (u - u * u + u**3 / 3)
        samples.append(Sample(
            elapsed, tuple(p + v * travel_time for p, v in zip(position, velocity)), orientation,
            tuple(v * (1 - u)**2 for v in velocity),
            tuple(-2 * (v / seconds) * (1 - u) for v in velocity),
        ))
    return tuple(samples)


def rest_to_rest(start, goal, goal_orientation, limits, slots):
    """Sample a straight quintic leg whose analytic peak derivatives fit the limits."""
    end_rotation = goal_orientation
    dot = sum(a * b for a, b in zip(start.orientation, end_rotation))
    if dot < 0:
        end_rotation = tuple(-value for value in end_rotation)
    angle = acos(min(1.0, abs(dot)))
    distance = dist(start.position, goal)
    interval = round(limits.sample_period_sec * SECOND_NS)
    duration = checked_duration(max(
        interval / SECOND_NS,
        PEAK_SPEED * (distance / limits.max_speed_mps),
        sqrt(PEAK_ACCELERATION * (distance / limits.max_acceleration_mps2)),
        2 * PEAK_SPEED * (angle / limits.max_angular_speed_radps),
    ), slots, interval)
    seconds = duration / SECOND_NS
    delta = tuple(b - a for a, b in zip(start.position, goal))
    samples = []
    for elapsed in offsets(duration, interval)[1:]:
        u = elapsed / duration
        if elapsed == duration:
            samples.append(Sample(start.elapsed_ns + elapsed, goal, end_rotation, ORIGIN, ORIGIN))
            continue
        phase = u**3 * (10 + u * (-15 + 6 * u))
        velocity = 30 * (u * (1 - u))**2 / seconds
        acceleration = 60 * u * (1 - u) * (1 - 2 * u) / seconds**2
        if angle > 1e-6:
            weights = sin((1 - phase) * angle) / sin(angle), sin(phase * angle) / sin(angle)
        else:
            weights = 1 - phase, phase
        rotation = unit(tuple(weights[0] * a + weights[1] * b for a, b in zip(start.orientation, end_rotation)))
        samples.append(Sample(
            start.elapsed_ns + elapsed,
            tuple(a + phase * d for a, d in zip(start.position, delta)),
            rotation, tuple(d * velocity for d in delta), tuple(d * acceleration for d in delta),
        ))
    return tuple(samples)


def local_trajectory(snapshot, route, braking, goal_orientation, padding, limits, max_voxel_checks):
    """Try local endpoints along the route, preferring the farthest clear shortcut."""
    stop = braking[-1]
    available = limits.horizon_m - dist(braking[0].position, stop.position)
    options = []
    for first, last in zip(route, route[1:]):
        length = dist(first, last)
        if length > available:
            fraction = available / length
            options.append(tuple(a + fraction * (b - a) for a, b in zip(first, last)))
            break
        options.append(last)
        available -= length
        if available <= 0:
            break
    if len(route) == 1:
        options.append(stop.position)

    detail = "no reachable local waypoint inside the planning region"
    remaining = max_voxel_checks
    for waypoint in reversed(options):
        if waypoint == stop.position and len(route) > 1:
            continue
        sweep = swept_clearance(snapshot, (stop.position, waypoint), padding, remaining)
        remaining -= sweep.checked_cells
        if sweep.code != CheckClearance.Response.CLEAR:
            if remaining <= 0 or sweep.code == CheckClearance.Response.INVALID_CANDIDATE:
                raise ValueError("local voxel check budget exhausted")
            detail = sweep.detail
            continue
        orientation = goal_orientation if waypoint == route[-1] else stop.orientation
        try:
            motion = rest_to_rest(stop, waypoint, orientation, limits, limits.max_path_points - len(braking))
        except ValueError as error:
            detail = str(error)
            continue
        return braking + motion
    raise ValueError(detail)


def validate_motion(points, limits):
    """Check sampled motion states after structural and timestamp validation."""
    previous = None
    for point in points:
        position = point.pose.position
        velocity = point.linear_velocity
        acceleration = point.linear_acceleration
        rotation = point.pose.orientation
        orientation = unit((rotation.x, rotation.y, rotation.z, rotation.w))
        current = (position.x, position.y, position.z), (velocity.x, velocity.y, velocity.z), orientation
        elapsed = stamp_ns(point.time_from_start)
        if hypot(*current[1]) > limits.max_speed_mps + 1e-8:
            return "sample exceeds the linear speed limit"
        if hypot(acceleration.x, acceleration.y, acceleration.z) > limits.max_acceleration_mps2 + 1e-8:
            return "sample exceeds the linear acceleration limit"
        if previous is not None:
            seconds = (elapsed - previous[0]) / SECOND_NS
            if dist(current[0], previous[1]) > limits.max_speed_mps * seconds + 1e-8:
                return "sample displacement exceeds the linear speed limit"
            if dist(current[1], previous[2]) > limits.max_acceleration_mps2 * seconds + 1e-8:
                return "sample velocity change exceeds the linear acceleration limit"
            chord = min(dist(orientation, previous[3]), dist(orientation, tuple(-value for value in previous[3])))
            if 4 * asin(min(1.0, chord / 2)) > limits.max_angular_speed_radps * seconds + 1e-8:
                return "sample orientation change exceeds the angular speed limit"
        previous = elapsed, *current
    if hypot(*previous[2]) > 1e-8:
        return "local candidate must end at rest"
    return ""
