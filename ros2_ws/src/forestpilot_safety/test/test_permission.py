from forestpilot_interfaces.msg import SafetyStatus, TrajectoryCandidate
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_safety.permission import permission_denial


def test_permission_needs_health_and_fresh_matching_clearance():
    candidate = TrajectoryCandidate(trajectory_id=12, map_revision=34)
    candidate.header.stamp.sec = 1
    candidate.expires_at.sec = 2
    healthy = SafetyStatus(state=SafetyStatus.NORMAL, inputs_healthy=True)
    healthy.header.stamp.sec = 1
    proof = CheckClearance.Response(
        result=CheckClearance.Response.CLEAR, trajectory_id=12, map_revision=34
    )
    proof.checked_at.sec = 1
    now = 1_100_000_000
    max_age = 200_000_000
    assert not permission_denial(healthy, candidate, proof, 34, now, max_age)
    assert permission_denial(healthy, candidate, None, 34, now, max_age)
    assert permission_denial(healthy, candidate, proof, 99, now, max_age)
    assert permission_denial(healthy, candidate, proof, 34, now + max_age, max_age)
    proof.trajectory_id = 13
    assert permission_denial(healthy, candidate, proof, 34, now, max_age)
    healthy.inputs_healthy = False
    assert permission_denial(healthy, candidate, proof, 34, now, max_age)
