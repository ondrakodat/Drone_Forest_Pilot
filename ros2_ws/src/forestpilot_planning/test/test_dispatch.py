from functools import partial
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from forestpilot_interfaces.msg import ExplorationTarget, OccupancyGrid3D, OccupancyVoxel
from forestpilot_planning.node import PathPlanner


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
