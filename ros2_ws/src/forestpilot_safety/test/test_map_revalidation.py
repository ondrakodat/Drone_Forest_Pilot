from types import SimpleNamespace

from forestpilot_interfaces.msg import NavigationPermission, SafetyStatus, TrajectoryCandidate
from forestpilot_safety.navigation import NavigationGuard, Received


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
