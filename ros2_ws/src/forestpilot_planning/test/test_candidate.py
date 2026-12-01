from forestpilot_interfaces.msg import TrajectoryCandidate, TrajectoryPoint
from forestpilot_planning.candidate import validate_candidate


def test_rejects_wrong_revision_expiry_offsets_and_non_finite_samples():
    candidate = TrajectoryCandidate(trajectory_id=2, map_revision=7)
    candidate.header.frame_id = "map"
    candidate.header.stamp.sec = 1
    candidate.expires_at.sec = 3
    candidate.points = [TrajectoryPoint(), TrajectoryPoint()]
    candidate.points[1].time_from_start.sec = 1
    now = 1_100_000_000
    assert not validate_candidate(candidate, "map", 7, now)
    assert validate_candidate(candidate, "map", 8, now)
    assert validate_candidate(candidate, "map", 7, 3_000_000_000)
    assert validate_candidate(candidate, "map", 7, 2_500_000_000)
    candidate.points[1].time_from_start.sec = 0
    assert validate_candidate(candidate, "map", 7, now)
    candidate.points[1].time_from_start.sec = 1
    candidate.points[0].linear_acceleration.x = float("inf")
    assert validate_candidate(candidate, "map", 7, now)
