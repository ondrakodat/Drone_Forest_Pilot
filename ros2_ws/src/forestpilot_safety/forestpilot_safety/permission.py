"""Fail closed unless recent independent clearance matches a live candidate."""

from forestpilot_health.relay import stamp_ns
from forestpilot_interfaces.msg import SafetyStatus
from forestpilot_interfaces.srv import CheckClearance


def permission_denial(safety, candidate, clearance, map_revision, now, max_age):
    """Return a denial reason. A caller issuing a lease must enforce its own expiry."""
    status_stamp = stamp_ns(safety.header.stamp)
    if (
        safety.state != SafetyStatus.NORMAL or not safety.inputs_healthy
        or status_stamp <= 0 or not 0 <= now - status_stamp <= max_age
    ):
        return "required inputs are unhealthy or their report is stale"
    if not candidate.trajectory_id or stamp_ns(candidate.expires_at) <= now:
        return "candidate has no identity or has expired"
    if not map_revision or candidate.map_revision != map_revision:
        return "candidate references a different map"
    if clearance is None or clearance.result != CheckClearance.Response.CLEAR:
        return "independent clearance has not confirmed the candidate"
    if clearance.trajectory_id != candidate.trajectory_id or clearance.map_revision != map_revision:
        return "clearance belongs to a different candidate or map"
    checked_at = stamp_ns(clearance.checked_at)
    start = stamp_ns(candidate.header.stamp)
    if checked_at <= 0 or not 0 < start <= now or not 0 <= now - checked_at <= max_age:
        return "clearance is stale or candidate has not started"
    return ""
