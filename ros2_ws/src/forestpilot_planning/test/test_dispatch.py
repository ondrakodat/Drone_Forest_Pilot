from functools import partial
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Odometry, Path
from rclpy.time import Time

from forestpilot_interfaces.msg import ExplorationTarget, OccupancyGrid3D, OccupancyVoxel
from forestpilot_interfaces.msg import NavigationPermission, TrajectoryCandidate, TrajectoryPoint
from forestpilot_planning.node import PathPlanner, PublishedPlan, pose_message


def occupancy(revision):
    message = OccupancyGrid3D(
        resolution=0.4, size=(8, 8, 8), revision=revision,
        voxels=[OccupancyVoxel(index=(1, 1, 1), state=OccupancyVoxel.FREE)],
    )
    message.header.frame_id = "odom"
    message.header.stamp.sec = revision
    return message


@pytest.mark.parametrize("goal_first", [False, True])
def test_dispatches_each_matching_revision_once_in_either_arrival_order(goal_first):
    clock = SimpleNamespace(nanoseconds=100)
    planner = SimpleNamespace(
        map=None, goal=None, frame="odom", last_revision=0, last_dispatch=None,
        steady=SimpleNamespace(now=lambda: clock),
        update=Mock(), update_timer=Mock(timer_period_ns=100),
    )
    planner.dispatch_matching_inputs = partial(PathPlanner.dispatch_matching_inputs, planner)
    map_input = partial(PathPlanner.receive_map, planner)
    goal_input = partial(PathPlanner.receive_goal, planner)
    old_goal = ExplorationTarget(target_id=7, map_revision=1)
    goal = ExplorationTarget(target_id=7, map_revision=2)
    if goal_first:
        goal_input(goal)
        map_input(occupancy(1))
    else:
        map_input(occupancy(2))
        goal_input(old_goal)
    planner.update.assert_not_called()
    planner.update_timer.reset.assert_not_called()

    if goal_first:
        map_input(occupancy(2))
    else:
        goal_input(goal)
    planner.update.assert_called_once()
    planner.update_timer.reset.assert_called_once()

    goal_input(goal)
    goal_input(ExplorationTarget(target_id=8, map_revision=2))
    map_input(occupancy(2))
    planner.update.assert_called_once()

    map_input(occupancy(3))
    planner.update.assert_called_once()
    goal_input(ExplorationTarget(target_id=8, map_revision=3))
    planner.update.assert_called_once()
    clock.nanoseconds += 100
    goal_input(ExplorationTarget(target_id=8, map_revision=3))
    assert planner.update.call_count == planner.update_timer.reset.call_count == 2


def test_newer_goal_can_wait_for_its_map_only_for_the_active_target():
    odometry = Odometry(child_frame_id="base_link")
    odometry.header.frame_id = "odom"
    odometry.pose.pose.orientation.w = 1.0
    target = ExplorationTarget(target_id=7, map_revision=3)
    target.goal.header.frame_id = "odom"
    target.goal.pose.orientation.w = 1.0
    snapshot = SimpleNamespace(revision=2)
    planner = SimpleNamespace(
        require_fresh=Mock(), map=(snapshot, 0), goal=(target, 0), odometry=(odometry, 0),
        allow_handoff=True, allow_map_revalidation=True, current_plan=SimpleNamespace(target_id=7),
        frame="odom", base="base_link", position_error=0.25, attitude_error=0.35,
        dimensions=(0.66, 0.66, 0.72), margin=0.1, uncertainty=0.05,
    )
    assert PathPlanner.inputs(planner, 0, 0)[:2] == (snapshot, 7)
    target.target_id = 8
    with pytest.raises(ValueError, match="goal for the latest map revision"):
        PathPlanner.inputs(planner, 0, 0)
    target.target_id = 7
    planner.allow_handoff = False
    with pytest.raises(ValueError, match="goal for the latest map revision"):
        PathPlanner.inputs(planner, 0, 0)


@pytest.mark.parametrize("map_revision", [2, 4])
def test_active_plan_keeps_a_newer_lease_when_map_and_goal_arrive_out_of_order(map_revision):
    now = Time(nanoseconds=1_100_000_000)
    steady = 5_100_000_000
    orientation = (0., 0., 0., 1.)
    start, target = (0., 0., 2.), (1., 0., 2.)
    endpoint = TrajectoryPoint(pose=pose_message(target, orientation))
    endpoint.time_from_start.sec = 2
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=1, points=[endpoint])
    candidate.header.stamp.sec = 1
    candidate.expires_at.sec = 3
    permission = NavigationPermission(trajectory_id=11, map_revision=3, granted=True)
    permission.header.frame_id = "odom"
    permission.header.stamp.sec = 1
    permission.expires_at.sec, permission.expires_at.nanosec = 1, 200_000_000
    planner = SimpleNamespace(
        frame="odom", pending_plan=None, current_plan=PublishedPlan(candidate, Path(), 7, "route", 0, 0),
        permission=(permission, steady), allow_map_revalidation=True, in_vehicle_mode=Mock(return_value=True),
        goal=(ExplorationTarget(target_id=7, map_revision=3), steady), report=Mock(),
    )
    planner.live_lease = partial(PathPlanner.live_lease, planner)
    snapshot = SimpleNamespace(revision=map_revision)
    args = snapshot, 7, start, target, orientation, (0., 0., 0.)
    assert PathPlanner.handoff_start(planner, *args, now, steady) is None
    assert planner.current_plan.candidate.map_revision == 3
    assert planner.report.call_args.args[3:5] == (3, 11)
    assert candidate.map_revision == 1

    planner.current_plan = PublishedPlan(candidate, Path(), 7, "route", 0, 0)
    for identity, revision, valid_until in ((12, 3, 200_000_000), (11, 0, 200_000_000), (11, 3, 100_000_000)):
        permission.trajectory_id, permission.map_revision = identity, revision
        permission.expires_at.nanosec = valid_until
        with pytest.raises(ValueError, match="no live lease"):
            PathPlanner.handoff_start(planner, *args, now, steady)
