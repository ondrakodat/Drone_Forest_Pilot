from math import dist, hypot, sqrt

import pytest

from forestpilot_interfaces.msg import TrajectoryPoint
from forestpilot_planning.local_motion import MotionLimits, brake, local_trajectory, rest_to_rest, rotate
from forestpilot_planning.local_motion import stationary_windows, validate_motion
from forestpilot_planning.node import endpoint_matches_goal
from test_global_path import grid

IDENTITY = (0.0, 0.0, 0.0, 1.0)


def test_braking_respects_measured_velocity_and_motion_limits():
    limits = MotionLimits()
    initial = (2.5, 3.5, 2.5)
    yaw_quarter_turn = (0.0, 0.0, sqrt(0.5), sqrt(0.5))
    speed = rotate((0.6, 0.0, 0.0), yaw_quarter_turn)
    samples = brake(initial, yaw_quarter_turn, speed, limits)
    assert samples[0].position == initial and samples[0].velocity == pytest.approx((0, 0.6, 0))
    assert samples[-1].position == pytest.approx((2.5, 3.8, 2.5))
    assert hypot(*samples[-1].velocity) == 0
    assert max(hypot(*sample.acceleration) for sample in samples) == pytest.approx(limits.max_acceleration_mps2)

    with pytest.raises(ValueError, match="current speed"):
        brake(initial, IDENTITY, (1.01, 0, 0), limits)
    with pytest.raises(ValueError, match="stopping distance"):
        brake(initial, IDENTITY, (0.6, 0, 0), MotionLimits(horizon_m=0.1))


def test_local_waypoint_falls_back_when_the_far_shortcut_is_occluded():
    start, corner, goal = (2.5, 2.5, 2.5), (2.5, 4.5, 2.5), (4.5, 4.5, 2.5)
    limits = MotionLimits(horizon_m=4.0)
    stopped = brake(start, IDENTITY, (0.0, 0.0, 0.0), limits)
    samples = local_trajectory(grid(occupied={(3, 3, 2)}), (start, corner, goal), stopped,
                               (0.0, 0.0, 1.0, 0.0), 0.2, limits, 5_000)
    assert samples[-1].position == corner
    assert samples[-1].orientation == IDENTITY
    assert samples[-1].velocity == (0.0, 0.0, 0.0)
    assert all(0 <= dist(start, sample.position) <= limits.horizon_m for sample in samples)
    assert all(a.elapsed_ns < b.elapsed_ns for a, b in zip(samples, samples[1:]))
    assert max(hypot(*sample.velocity) for sample in samples) <= limits.max_speed_mps
    assert max(hypot(*sample.acceleration) for sample in samples) <= limits.max_acceleration_mps2


def test_local_horizon_clips_direct_segment_and_final_rotation_occurs_at_goal():
    start, goal = (2.5, 2.5, 2.5), (6.5, 2.5, 2.5)
    yaw = (0.0, 0.0, 1.0, 0.0)
    limits = MotionLimits()
    stopped = brake(start, IDENTITY, (0.0, 0.0, 0.0), limits)
    samples = local_trajectory(grid(), (start, goal), stopped, yaw, 0.2, limits, 5_000)
    assert samples[-1].position == (5.5, 2.5, 2.5) and samples[-1].orientation == IDENTITY
    goal = (3.5, 2.5, 2.5)
    samples = local_trajectory(grid(), (start, goal), stopped, yaw, 0.2, limits, 5_000)
    assert samples[-1].position == goal and samples[-1].orientation == yaw


def test_motion_validator_rejects_bad_samples_and_impossible_intervals():
    start, finish = TrajectoryPoint(), TrajectoryPoint()
    finish.time_from_start.sec = 1
    assert not validate_motion((start, finish), MotionLimits())
    start.linear_velocity.x = 1.1
    assert "speed limit" in validate_motion((start, finish), MotionLimits())
    start.linear_velocity.x = 0.9
    assert "velocity change" in validate_motion((start, finish), MotionLimits())
    start.linear_acceleration.x = 1.2
    assert "acceleration limit" in validate_motion((start, finish), MotionLimits())
    start.linear_velocity.x = start.linear_acceleration.x = 0.0
    finish.pose.position.x = 1.2
    assert "displacement" in validate_motion((start, finish), MotionLimits())
    finish.pose.position.x = 0.0
    finish.pose.orientation.z = 1.0
    finish.pose.orientation.w = 0.0
    assert "angular speed" in validate_motion((start, finish), MotionLimits())


def test_handoff_windows_preserve_the_braking_motion_and_bound_sample_count():
    limits = MotionLimits()
    braking = brake((2.5, 2.5, 2.5), IDENTITY, (0.2, 0.0, 0.0), limits)
    samples = braking + rest_to_rest(braking[-1], (3.0, 2.5, 2.5), IDENTITY, limits, slots=100)
    priming, settle = 2_200_000_000, 2_000_000_000
    timed, settled = stationary_windows(samples, priming, settle, len(samples) + 2)
    assert timed[:len(braking)] == list(braking)
    assert timed[len(braking)].position == braking[-1].position
    assert timed[len(braking)].elapsed_ns == braking[-1].elapsed_ns + priming
    assert settled == samples[-1].elapsed_ns + priming
    assert timed[-1].elapsed_ns == settled + settle
    assert timed[-1].position == timed[-2].position == samples[-1].position
    with pytest.raises(ValueError, match="sample budget"):
        stationary_windows(samples, priming, settle, len(samples) + 1)


def test_handoff_endpoint_rejects_a_retreat_or_lateral_goal_change():
    position, endpoint = (0.0, 0.0, 2.5), (0.3, 0.0, 2.5)
    assert endpoint_matches_goal(position, endpoint, (0.5, 0.0, 2.5))
    assert not endpoint_matches_goal(position, endpoint, (0.15, 0.0, 2.5))
    assert not endpoint_matches_goal(position, endpoint, (-0.5, 0.0, 2.5))
    assert not endpoint_matches_goal(position, endpoint, (0.0, 1.0, 2.5))
    assert endpoint_matches_goal((0.27, 0.02, 2.5), endpoint, (0.0, 1.0, 2.5))
