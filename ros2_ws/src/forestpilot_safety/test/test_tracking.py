from types import SimpleNamespace

from forestpilot_interfaces.msg import TrajectoryCandidate, TrajectoryPoint
from forestpilot_planning.local_motion import MotionLimits
from forestpilot_safety.navigation import NavigationGuard
from test_collision import known_grid


def test_executing_trajectory_uses_timed_tracking_and_still_checks_obstacles():
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=1)
    candidate.header.frame_id = "odom"
    candidate.header.stamp.sec = 1
    candidate.expires_at.sec = 7
    for offset, x in ((0, 2.5), (2, 3.5), (4, 4.5), (5, 4.5)):
        point = TrajectoryPoint()
        point.time_from_start.sec = offset
        point.pose.position.x = x
        point.pose.position.y = point.pose.position.z = 3.5
        point.pose.orientation.w = 1.0
        candidate.points.append(point)

    guard = NavigationGuard.__new__(NavigationGuard)
    guard.frame, guard.start_error, guard.velocity_error = "odom", 0.4, 0.5
    guard.limits, guard.candidate_age, guard.max_checks = MotionLimits(), 6_000_000_000, 20_000
    planner = SimpleNamespace(trajectory_id=11, map_revision=1)
    now = 3_000_000_000
    orientation = (0.0, 0.0, 0.0, 1.0)
    tracking = (3.5, 3.5, 3.5), orientation, (0.5, 0.0, 0.0), 0.25
    off_path = (3.5, 4.1, 3.5), orientation, (0.5, 0.0, 0.0), 0.25
    wrong_velocity = tracking[0], orientation, (0.0, 0.65, 0.0), 0.25

    assert "candidate start" in guard.verify_trajectory(candidate, known_grid(), planner, tracking, now)
    assert guard.verify_trajectory(candidate, known_grid(), planner, tracking, now, executing=True) == ""
    assert "executing trajectory" in guard.verify_trajectory(
        candidate, known_grid(), planner, off_path, now, executing=True,
    )
    assert "executing trajectory" in guard.verify_trajectory(
        candidate, known_grid(), planner, wrong_velocity, now, executing=True,
    )
    assert "occupied voxel" in guard.verify_trajectory(
        candidate, known_grid(blocked=(4, 3, 3)), planner, tracking, now, executing=True,
    )
