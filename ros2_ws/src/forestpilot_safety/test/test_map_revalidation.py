from types import SimpleNamespace

from forestpilot_interfaces.msg import NavigationPermission, SafetyStatus, TrajectoryCandidate, TrajectoryPoint
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_safety.navigation import ClearanceWindow, NavigationGuard, Received


def test_revalidation_is_bounded_by_the_already_issued_lease_on_both_clocks():
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=17)
    lease = NavigationPermission(trajectory_id=11, map_revision=17, granted=True)
    lease.header.stamp.sec = 1
    lease.expires_at.sec, lease.expires_at.nanosec = 1, 200_000_000
    guard = SimpleNamespace(last_grant=Received(lease, 5_000_000_000))
    live = lambda ros, steady: NavigationGuard.current_grant(guard, candidate, ros, steady)

    assert live(1_100_000_000, 5_100_000_000)
    assert not live(1_200_000_000, 5_100_000_000)
    assert not live(1_100_000_000, 5_200_000_000)
    candidate.map_revision = 18
    assert not live(1_100_000_000, 5_100_000_000)
    guard.last_grant = None
    assert not live(1_100_000_000, 5_100_000_000)


def test_waiting_for_new_clearance_produces_no_lease_extension():
    published = []
    guard = SimpleNamespace(map_candidate=TrajectoryCandidate(map_revision=18),
                            permission=SimpleNamespace(publish=published.append))
    safety = SafetyStatus(state=SafetyStatus.NORMAL)
    NavigationGuard.publish(guard, safety, None, None, None, True, 0, 0)
    assert published == []


def test_stalled_clock_cannot_renew_or_rebind_an_existing_lease():
    issued = 1_000_000_000
    receipt = 5_000_000_000
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=17, points=[TrajectoryPoint()])
    candidate.header.stamp.sec = 1
    candidate.expires_at.sec = 2
    candidate.points[-1].time_from_start.sec = 1
    lease = NavigationPermission(trajectory_id=11, map_revision=17, granted=True)
    lease.header.stamp.sec = 1
    lease.expires_at.sec, lease.expires_at.nanosec = 1, 200_000_000
    proof = CheckClearance.Response(result=CheckClearance.Response.CLEAR, trajectory_id=11, map_revision=17)
    proof.checked_at.sec = 1
    safety = SafetyStatus(state=SafetyStatus.NORMAL, inputs_healthy=True)
    safety.header.stamp.sec = 1

    guard = NavigationGuard.__new__(NavigationGuard)
    guard.allow_map_revalidation = True
    guard.last_grant = Received(lease, receipt)
    guard.lease = 200_000_000
    guard.proof_age = 350_000_000
    guard.map = Received(SimpleNamespace(revision=17), receipt)
    guard.map_candidate = None
    guard.source_deadline = lambda *_: 2_000_000_000
    published = []
    guard.permission = SimpleNamespace(publish=published.append)
    guard.publish(safety, candidate, proof, None, False, receipt + 100_000_000, 2_000_000_000)
    assert not published and guard.last_grant.steady == receipt

    revised = TrajectoryCandidate(trajectory_id=11, map_revision=18)
    guard.map_candidate = revised
    guard.bound_candidate = None
    guard.map_window = ClearanceWindow()
    guard.verify_trajectory = lambda *_, **__: ""
    proof.map_revision = 18
    guard.independent_proof = lambda *_: (proof, "")
    snapshot = SimpleNamespace(revision=18)
    planner = SimpleNamespace(map_revision=17)
    assert guard.revalidate_map(candidate, snapshot, planner, None, issued, receipt + 150_000_000) == (
        candidate, None, "",
    )
    assert guard.bound_candidate is None
    assert not guard.current_grant(candidate, issued, receipt + 200_000_000)
