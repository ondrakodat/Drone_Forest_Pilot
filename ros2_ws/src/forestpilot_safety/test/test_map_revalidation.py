import json
from types import SimpleNamespace
from unittest.mock import Mock

from forestpilot_interfaces.msg import NavigationPermission, SafetyStatus, TrajectoryCandidate, TrajectoryPoint
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_safety.navigation import ClearanceWindow, NavigationGuard, Received
from forestpilot_safety.revalidation_timing import RevalidationTiming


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


def test_clearance_retries_a_reply_from_a_server_still_on_the_previous_map():
    guard = NavigationGuard.__new__(NavigationGuard)
    guard.timing = None
    guard.proof_age = 350_000_000
    guard.lease = 200_000_000
    guard.clearance = Mock()
    guard.clearance.service_is_ready.return_value = True
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=18)
    behind = CheckClearance.Response(result=CheckClearance.Response.MAP_UNAVAILABLE,
                                     trajectory_id=11, map_revision=17)
    behind.checked_at.sec = 1
    future = Mock()
    future.done.return_value = True
    future.cancelled.return_value = False
    future.exception.return_value = None
    future.result.return_value = behind
    guard.map_window = ClearanceWindow(in_flight=Received(future, 5_000_000_000))

    assert guard.independent_proof(candidate, 1_000_000_000, 5_010_000_000, guard.map_window) == (
        None, "waiting for independent clearance",
    )
    assert guard.map_window.proof is None
    guard.clearance.call_async.assert_not_called()

    repeated = guard.clearance.call_async.return_value
    repeated.done.return_value = True
    repeated.cancelled.return_value = False
    repeated.exception.return_value = None
    repeated.result.return_value = CheckClearance.Response(result=CheckClearance.Response.CLEAR,
                                                            trajectory_id=11, map_revision=18)
    repeated.result.return_value.checked_at.sec = 1
    assert guard.independent_proof(candidate, 1_020_000_000, 5_020_000_000, guard.map_window)[0] is None
    assert guard.clearance.call_async.call_args.args[0].candidate == candidate
    assert guard.independent_proof(candidate, 1_030_000_000, 5_030_000_000, guard.map_window) == (
        repeated.result.return_value, "",
    )


def test_clearance_does_not_retry_absent_requested_or_newer_maps():
    guard = NavigationGuard.__new__(NavigationGuard)
    guard.timing = None
    guard.proof_age = 350_000_000
    guard.lease = 200_000_000
    guard.clearance = Mock()
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=18)
    for revision in (0, 18, 19):
        reply = CheckClearance.Response(result=CheckClearance.Response.MAP_UNAVAILABLE,
                                        trajectory_id=11, map_revision=revision, detail="map unavailable")
        reply.checked_at.sec = 1
        guard.map_window = ClearanceWindow(proof=Received(reply, 5_000_000_000))
        assert guard.independent_proof(candidate, 1_000_000_000, 5_000_000_000, guard.map_window) == (
            None, "map unavailable",
        )
    guard.clearance.call_async.assert_not_called()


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
    guard.timing = None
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


def test_timing_keeps_requests_separate_and_flushes_a_superseded_revision(monkeypatch):
    clock = iter((12, 14, 17, 18, 19, 20))
    monkeypatch.setattr("forestpilot_safety.revalidation_timing.monotonic_ns", lambda: next(clock))
    node = Mock()
    trace = RevalidationTiming(node)
    lease = NavigationPermission(trajectory_id=11, map_revision=17)
    lease.header.stamp.sec = 1
    lease.expires_at.sec, lease.expires_at.nanosec = 1, 200_000_000
    trace.begin(18, Received(lease, 5), 10)
    trace.local_check(13)
    trace.request(15)
    trace.reply()
    trace.reply()
    trace.request(18)
    trace.begin(19, Received(lease, 5), 18)
    trace.finish("renewed", published_at=23)
    first, last = (json.loads(call.args[0].data) for call in node.create_publisher.return_value.publish.call_args_list)
    assert first["outcome"] == "superseded" and first["map_revision"] == 18
    assert first["map_decoded_ns"] == 12 and first["local_checks_ns"] == [1]
    assert first["requests"] == [{"sent_ns": 15, "reply_ns": 17}, {"sent_ns": 18}]
    assert first["previous_deadline_ns"] == 200_000_005
    assert last["outcome"] == "renewed" and last["finished_ns"] == 23 and last["requests"] == []
