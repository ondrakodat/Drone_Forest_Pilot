from functools import partial
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Odometry, Path
from rclpy.time import Time

from forestpilot_interfaces.msg import ExplorationTarget, InputStatus, OccupancyGrid3D, OccupancyVoxel
from forestpilot_interfaces.msg import NavigationPermission, NavigationStatus, TrajectoryCandidate, TrajectoryPoint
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


def test_lease_rejection_records_the_planner_clocks_and_observed_permission():
    lease = NavigationPermission(trajectory_id=11, map_revision=18, detail="planner report is stale")
    lease.header.stamp.sec, lease.expires_at.sec = 1, 2
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=17)
    candidate.expires_at.sec = 2
    planner = SimpleNamespace(lease_rejections=Mock(), permission=(lease, 5_000_000_000), frame="odom",
                              goal=(ExplorationTarget(target_id=7, map_revision=19), 0))
    with pytest.raises(ValueError, match="no live lease"):
        PathPlanner.reject_missing_lease(planner, candidate, 19, 990_000_000, 5_010_000_000)
    record = json.loads(planner.lease_rejections.publish.call_args.args[0].data)
    assert (record["candidate_revision"], record["map_revision"], record["goal_revision"]) == (17, 19, 19)
    assert record["permission"]["issued_ros_ns"] - record["ros_now_ns"] == 10_000_000
    assert record["steady_now_ns"] - record["permission"]["received_steady_ns"] == 10_000_000
    assert record["permission"]["detail"] == "planner report is stale"


def test_withdrawal_trace_links_an_active_candidate_to_the_rejection_reason():
    ros = Time(nanoseconds=1_020_000_000)
    clock = SimpleNamespace(now=lambda: ros)
    candidate = TrajectoryCandidate(trajectory_id=11, map_revision=17)
    successor = TrajectoryCandidate(trajectory_id=12, map_revision=17)
    permission = NavigationPermission(trajectory_id=11, map_revision=17, granted=True)
    permission.expires_at.sec = 2
    goal = ExplorationTarget(target_id=7, map_revision=18)
    goal.goal.header.stamp = Time(nanoseconds=1_040_000_000).to_msg()
    planner = SimpleNamespace(
        get_clock=lambda: clock, steady=SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=55)),
        frame="odom", paths=Mock(), candidates=Mock(), withdrawals=Mock(), report=Mock(), last_status=None,
        current_plan=PublishedPlan(candidate, Path(), 7, "route", 0, 0),
        pending_plan=PublishedPlan(successor, Path(), 7, "route", 0, 0),
        permission=(permission, 50), goal=(goal, 50), map=None, odometry=None, health=None, vehicle=None,
    )
    planner.trace_withdrawal = partial(PathPlanner.trace_withdrawal, planner)
    PathPlanner.clear(planner, NavigationStatus.REJECTED, "goal is future-dated", 17)
    assert planner.current_plan is None and planner.pending_plan is None
    assert planner.candidates.publish.call_args.args[0].trajectory_id == 0
    record = json.loads(planner.withdrawals.publish.call_args.args[0].data)
    assert record["trajectory_id"] == record["permission"]["trajectory_id"] == 11
    assert record["pending_trajectory_id"] == 12
    assert record["goal_revision"] == 18 and record["withdrawal_revision"] == 17
    assert record["goal_ros_ns"] - record["ros_now_ns"] == 20_000_000
    assert record["steady_now_ns"] - record["permission"]["received_steady_ns"] == 5
    assert record["detail"] == "goal is future-dated"

    PathPlanner.clear(planner, NavigationStatus.REJECTED, "goal is future-dated", 17)
    planner.withdrawals.publish.assert_called_once()


def health_report(stamp, state=InputStatus.VALID):
    time = Time(nanoseconds=stamp).to_msg()
    report = InputStatus(input_name="localization", state=state, last_valid_stamp=time)
    report.header.stamp = time
    return report


@pytest.fixture
def health_planner():
    clock = SimpleNamespace(nanoseconds=1_040_000_000)
    steady = SimpleNamespace(nanoseconds=5_040_000_000)
    pose = Odometry()
    goal = ExplorationTarget(target_id=7)
    pose.header.stamp = goal.goal.header.stamp = Time(nanoseconds=clock.nanoseconds).to_msg()
    planner = SimpleNamespace(
        health=None, pending_health=None, get_clock=lambda: SimpleNamespace(now=lambda: clock),
        steady=SimpleNamespace(now=lambda: steady), max_age=50_000_000, goal_max_age=50_000_000,
        map=(SimpleNamespace(stamp=clock.nanoseconds), steady.nanoseconds),
        odometry=(pose, steady.nanoseconds), goal=(goal, steady.nanoseconds),
    )
    planner.activate_health = partial(PathPlanner.activate_health, planner)
    return planner, clock, steady


def test_future_health_waits_for_the_clock_without_extending_the_older_report(health_planner):
    planner, clock, steady = health_planner
    old = health_report(1_000_000_000)
    future = health_report(1_080_000_000)
    PathPlanner.receive_health(planner, old)
    PathPlanner.receive_health(planner, future)
    PathPlanner.require_fresh(planner, clock.nanoseconds, steady.nanoseconds)
    assert planner.health[0] == old

    clock.nanoseconds, steady.nanoseconds = 1_060_000_000, 5_060_000_000
    with pytest.raises(ValueError, match="localization report is stale"):
        PathPlanner.require_fresh(planner, clock.nanoseconds, steady.nanoseconds)

    clock.nanoseconds, steady.nanoseconds = 1_080_000_000, 5_080_000_000
    PathPlanner.require_fresh(planner, clock.nanoseconds, steady.nanoseconds)
    assert planner.health == (future, 5_040_000_000) and planner.pending_health is None


def test_invalid_health_revokes_the_previous_and_queued_healthy_reports(health_planner):
    planner, clock, steady = health_planner
    PathPlanner.receive_health(planner, health_report(1_040_000_000))
    PathPlanner.receive_health(planner, health_report(1_060_000_000))
    invalid = health_report(1_040_000_000, InputStatus.INVALID)
    PathPlanner.receive_health(planner, invalid)
    clock.nanoseconds, steady.nanoseconds = 1_060_000_000, 5_060_000_000
    with pytest.raises(ValueError, match="localization health is invalid"):
        PathPlanner.require_fresh(planner, clock.nanoseconds, steady.nanoseconds)
    assert planner.health[0] == invalid and planner.pending_health is None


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
        goal=(ExplorationTarget(target_id=7, map_revision=3), steady), report=Mock(), lease_rejections=None,
    )
    planner.live_lease = partial(PathPlanner.live_lease, planner)
    planner.reject_missing_lease = partial(PathPlanner.reject_missing_lease, planner)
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
