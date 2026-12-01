"""Validate the structure of a timed local navigation candidate."""

from math import isfinite

from forestpilot_health.relay import is_unit_quaternion, stamp_ns


def validate_candidate(candidate, frame, revision, now_ns):
    """Return a rejection reason or an empty string after structural validation."""
    start = stamp_ns(candidate.header.stamp)
    expiry = stamp_ns(candidate.expires_at)
    if not frame or candidate.header.frame_id != frame:
        return "candidate uses the wrong frame"
    if candidate.trajectory_id == 0 or revision == 0 or candidate.map_revision != revision:
        return "candidate ID is missing or map revision does not match"
    if start <= 0 or expiry <= max(start, now_ns):
        return "missing, invalid or expired candidate timestamps"
    if len(candidate.points) < 2:
        return "candidate requires a start and at least one subsequent point"

    previous = -1
    for point in candidate.points:
        elapsed = stamp_ns(point.time_from_start)
        if elapsed <= previous or (previous == -1 and elapsed != 0):
            return "candidate offsets must start at zero and strictly increase"
        if not 0 <= point.time_from_start.nanosec < 1_000_000_000:
            return "invalid candidate offset"
        if not is_unit_quaternion(point.pose.orientation):
            return "invalid orientation"
        for vector in (point.pose.position, point.linear_velocity, point.linear_acceleration):
            if not all(isfinite(value) for value in (vector.x, vector.y, vector.z)):
                return "non-finite motion state"
        previous = elapsed
    if start + previous < now_ns:
        return "candidate ends before the current time"
    if start + previous > expiry:
        return "candidate ends after it expires"
    return ""
