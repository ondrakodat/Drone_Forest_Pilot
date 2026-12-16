from collections import deque
from dataclasses import replace
from itertools import product
from math import dist, pi
from unittest.mock import Mock

import pytest
import rclpy
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from rclpy.time import Time
from std_srvs.srv import Trigger
from forestpilot_interfaces.msg import InputStatus, MissionStatus, OccupancyGrid3D, OccupancyVoxel
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.snapshot import CellState, OccupancySnapshot, face_neighbors
from forestpilot_safety.collision import swept_clearance

from forestpilot_exploration import frontiers
from forestpilot_exploration.frontiers import Observation, SearchSettings, choose_observation, frontier_groups, gain_from
from forestpilot_exploration.frontiers import closest_views, in_view, reachable_centers, viewing_pose
from forestpilot_exploration.node import FrontierExplorer


def corridor_map(*, observed=False, wall=False, both_ends=False):
    msg = OccupancyGrid3D(resolution=1.0, size=(13, 13, 7), revision=7)
    msg.header.frame_id = "odom"
    msg.header.stamp.sec = 1
    for x, y, z in product(range(13), range(13), range(7)):
        inside = (1 <= y <= 5 or 7 <= y <= 11) and 1 <= z <= 5
        if inside and (x >= 8 or both_ends and x == 0) and not observed:
            continue
        free = inside and 1 <= x <= 7 and (not wall or x != 5)
        msg.voxels.append(OccupancyVoxel(
            index=(x, y, z), state=OccupancyVoxel.FREE if free else OccupancyVoxel.OCCUPIED,
        ))
    return msg


def corridor(**options):
    return OccupancySnapshot(corridor_map(**options))


def test_faces_group_3d_frontiers_and_exclude_map_exterior():
    snapshot = corridor()
    groups, faces = frontier_groups(snapshot, set(snapshot.indices(CellState.FREE)))
    assert len(groups) == 2 and len(faces) == 50
    assert len(groups[0].cells) == 25
    assert groups[0].center == (7.5, 3.5, 3.5)
    assert all(neighbor[0] == 8 for unknown in faces.values() for neighbor in unknown)


@pytest.mark.parametrize("radius", [0, 1, 2])
def test_reachable_faces_match_full_cube_checks_across_a_wall_and_a_hole(radius):
    settings = SearchSettings()
    center = (radius + 1, 3, 3)
    for wall in ((False, True) if radius < 2 else (False,)):
        snapshot = corridor(wall=wall)
        start = snapshot.center(center)
        hole = (7 if radius == 2 else 4, 2, 4)
        free = set(snapshot.indices(CellState.FREE)) - {hole}
        parents = {center: None}
        queue = deque([center])
        while queue:
            cell = queue.popleft()
            for neighbor in face_neighbors(cell):
                envelope = product(*(range(axis - radius, axis + radius + 1) for axis in neighbor))
                if neighbor not in parents and all(index in free for index in envelope):
                    parents[neighbor] = cell
                    queue.append(neighbor)
        actual, _ = reachable_centers(snapshot, free, start, float(radius), settings)
        assert list(actual.items()) == list(parents.items())


def test_view_search_matches_exhaustive_order_with_ties_and_heading_cost():
    settings = SearchSettings(max_viewpoints=2, sensor_offset_m=(0., 0., 0.))
    target = (4., 0., 0.)
    allowed = {(0, 1, 0): (0., 1., 0.), (0, -1, 0): (0., -1., 0.),
               (1, 0, 0): (1., 0., 0.), (-6, 0, 0): (-6., 0., 0.)}
    distances = dict(zip(allowed, (1., 1., 2., 10.)))
    for heading in (0., -1., 1.):
        def cost(cell, yaw):
            return distances[cell] + abs(yaw - heading)

        exhaustive = []
        for cell, station in allowed.items():
            yaw, sensor = viewing_pose(station, target, settings)
            if in_view(sensor, yaw, target, settings):
                value = cost(cell, yaw)
                exhaustive.append((value + 0.25 * dist(sensor, target), cell, yaw, sensor, value))
        assert closest_views(allowed.items(), distances, target, settings, cost) == sorted(exhaustive)[:2]


def test_multiple_groups_share_a_partial_search_with_the_same_result_as_full_bfs(monkeypatch):
    snapshot = corridor(both_ends=True)
    start = (4.5, 3.5, 3.5)
    settings = SearchSettings(max_viewpoints=1, sensor_offset_m=(0., 0., 0.))
    geometry = frontiers.frontier_geometry(snapshot)
    expanded = Mock(wraps=face_neighbors)
    monkeypatch.setattr(frontiers, "neighbors", expanded)
    partial = choose_observation(snapshot, start, 0.74, settings, geometry=geometry)
    assert partial.observation is not None
    partial_count = expanded.call_count
    expanded.reset_mock()

    def exhaustive(stations, *args):
        return closest_views(list(stations), *args)

    monkeypatch.setattr(frontiers, "closest_views", exhaustive)
    assert choose_observation(snapshot, start, 0.74, settings, geometry=geometry) == partial
    assert 0 < partial_count < expanded.call_count


def test_standoff_is_reachable_and_excludes_the_disconnected_frontier():
    snapshot = corridor()
    start = (2.5, 3.5, 3.5)
    settings = SearchSettings(sensor_offset_m=(0., 0., 0.))
    plan = choose_observation(snapshot, start, 0.74, settings)
    goal = plan.observation
    assert goal is not None and goal.cell[0] < 7 and goal.cell[1] < 6
    assert plan.unavailable == 1 and not plan.completed
    assert goal.gain > 0 and goal.distance_m == pytest.approx(len(goal.path) - 1)
    assert goal.path[0] == start and goal.path[-1] == snapshot.center(goal.cell)
    assert swept_clearance(snapshot, goal.path, 0.74, 20_000).code == CheckClearance.Response.CLEAR
    continued = choose_observation(snapshot, goal.path[-1], 0.74, settings, preferred=goal).observation
    assert continued and (continued.cell, continued.yaw) == (goal.cell, goal.yaw)
    alternative = choose_observation(snapshot, start, 0.74, settings, excluded={goal.cell})
    assert alternative.observation and alternative.observation.cell != goal.cell


def test_occlusion_and_sensor_range_can_make_frontiers_unavailable():
    snapshot = corridor(wall=True)
    start = (2.5, 3.5, 3.5)
    free = set(snapshot.indices(CellState.FREE))
    groups, faces = frontier_groups(snapshot, free)
    settings = SearchSettings(sensor_offset_m=(0., 0., 0.))
    assert gain_from(snapshot, free, faces, groups[0].cells, start, 0, settings) == 0
    assert choose_observation(snapshot, start, 0.74, settings).observation is None
    short_range = SearchSettings(sensor_range_m=0.1, sensor_offset_m=(0., 0., 0.))
    assert choose_observation(corridor(), start, 0.74, short_range).observation is None


def test_heading_favors_the_frontier_requiring_less_rotation():
    snapshot = corridor(both_ends=True)
    start = (4.5, 3.5, 3.5)
    settings = SearchSettings(sensor_offset_m=(0., 0., 0.))
    right = choose_observation(snapshot, start, 0.74, settings, heading=0.0).observation
    left = choose_observation(snapshot, start, 0.74, settings, heading=-pi).observation
    assert right is not None and right.yaw == pytest.approx(0.0)
    assert left is not None and left.yaw == pytest.approx(pi)
    assert right.gain == left.gain and right.distance_m == left.distance_m

    distance_only = SearchSettings(sensor_offset_m=settings.sensor_offset_m, heading_cost_m_per_rad=0.0)
    assert choose_observation(snapshot, start, 0.74, distance_only, heading=0.0) == choose_observation(
        snapshot, start, 0.74, distance_only, heading=-pi,
    )


def test_observation_distance_limit_covers_the_path_from_the_current_pose():
    snapshot = corridor()
    start = (2.25, 3.5, 3.5)
    options = dict(sensor_offset_m=(0., 0., 0.))
    nearby = choose_observation(snapshot, start, 0.74, SearchSettings(max_observation_distance_m=0.75, **options))
    assert nearby.observation is not None
    assert nearby.observation.distance_m == pytest.approx(0.25)
    too_short = SearchSettings(max_observation_distance_m=0.1, **options)
    assert choose_observation(snapshot, start, 0.74, too_short, preferred=nearby.observation).observation is None


@pytest.mark.parametrize("blocked", [False, True])
def test_bounded_search_checks_the_short_diagonal_to_an_observation_pose(blocked):
    message = corridor_map()
    message.resolution = 0.4
    if blocked:
        for voxel in message.voxels:
            if tuple(voxel.index) == (3, 3, 3):
                voxel.state = OccupancyVoxel.OCCUPIED
                break
    snapshot = OccupancySnapshot(message)
    start = (1.12, 1.4, 1.4)
    goal = (3, 4, 3)
    free = set(snapshot.indices(CellState.FREE))
    settings = SearchSettings(sensor_offset_m=(0., 0., 0.), max_observation_distance_m=0.6)
    parents, distances = reachable_centers(snapshot, free, start, 0.0, settings)
    target = snapshot.center(goal)
    assert goal in parents and distances[goal] > settings.max_observation_distance_m
    assert dist(start, target) < settings.max_observation_distance_m

    choice = choose_observation(snapshot, start, 0.0, settings, excluded=free - {goal}).observation
    if blocked:
        assert choice is None
    else:
        assert choice is not None
        assert choice.path == (start, target)
        assert choice.distance_m == pytest.approx(dist(start, target))


def test_started_bounded_observation_keeps_its_pose_only_while_the_remaining_route_is_clear():
    snapshot = corridor()
    start = (2.5, 3.5, 3.5)
    target = (4.5, 3.5, 3.5)
    selected = Observation((4, 3, 3), (7.5, 3.5, 3.5), 0.37, (start, target), 2.0, 3)
    settings = SearchSettings(sensor_range_m=0.1, max_observation_distance_m=3.0)
    assert choose_observation(snapshot, start, 0.74, settings, preferred=selected).observation is None
    active = choose_observation(snapshot, start, 0.74, settings, preferred=selected, navigating=True).observation
    assert active is not None and active.path[-1] == target and active.yaw == selected.yaw
    assert active.gain is None
    blocked = choose_observation(corridor(wall=True), start, 0.74, settings, preferred=selected, navigating=True)
    assert blocked.observation is None


def test_completion_requires_observation_of_the_full_bounded_grid():
    settings = SearchSettings()
    start = (2.5, 3.5, 3.5)
    partial = corridor()
    full = corridor(observed=True)
    assert choose_observation(partial, start, 0.74, settings).observation is not None
    assert choose_observation(full, start, 0.74, settings).completed
    abandoned = choose_observation(partial, (8.5, 3.5, 3.5), 0.74, settings)
    assert not abandoned.completed and abandoned.observation is None and abandoned.unavailable == 2


@pytest.fixture
def explorer():
    rclpy.init(args=["--ros-args", "-r", "__ns:=/forestpilot_frontier_test"])
    try:
        explorer = FrontierExplorer()
        try:
            yield explorer
        finally:
            explorer.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("changed_map", ["wall", "origin"])
def test_selected_bounded_goal_rechecks_new_map_before_the_next_timer_tick(explorer, monkeypatch, changed_map):
    build_frontiers = Mock(wraps=frontiers.frontier_groups)
    monkeypatch.setattr(frontiers, "frontier_groups", build_frontiers)
    explorer.settings = replace(explorer.settings, max_observation_distance_m=0.60)
    stamp = explorer.get_clock().now().to_msg()
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id, pose.header.stamp = "odom", stamp
    pose.pose.pose.position = Point(x=2.25, y=3.5, z=3.5)
    pose.pose.pose.orientation.w = 1.0
    health = InputStatus(input_name="localization", state=InputStatus.VALID, last_valid_stamp=stamp)
    health.header.stamp = stamp
    explorer.receive_pose(pose)
    explorer.receive_health(health)
    assert explorer.command("start", Trigger.Request(), Trigger.Response()).success
    initial = corridor_map()
    initial.header.stamp = stamp
    explorer.receive_map(initial)
    explorer.update()
    assert explorer.mission.state == MissionStatus.TARGET_SELECTED
    target_id = explorer.mission.target_id
    assert build_frontiers.call_count == 1

    initial.revision += 1
    explorer.receive_map(initial)
    assert explorer.selected_revision == initial.revision
    assert explorer.mission.target_id == target_id
    assert build_frontiers.call_count == 1

    blocked = corridor_map(wall=changed_map == "wall")
    if changed_map == "origin":
        blocked.origin.x = 20.0
    blocked.header.stamp = stamp
    blocked.revision = initial.revision + 1
    explorer.receive_map(blocked)
    assert explorer.selection is None
    assert explorer.mission.state == MissionStatus.REPLANNING
    assert build_frontiers.call_count == 2


@pytest.fixture
def active_explorer(explorer, monkeypatch):
    clock = {"ros": 5_000_000_000, "steady": 10_000_000_000}
    monkeypatch.setattr(explorer.get_clock(), "now", lambda: Time(nanoseconds=clock["ros"]))
    monkeypatch.setattr(explorer.steady, "now", lambda: Time(nanoseconds=clock["steady"]))
    stamp = explorer.header().stamp
    pose = PoseWithCovarianceStamped(header=explorer.header())
    pose.pose.pose.position = Point(x=2.25, y=3.5, z=3.5)
    pose.pose.pose.orientation.w = 1.0
    explorer.receive_pose(pose)
    explorer.receive_health(InputStatus(
        header=explorer.header(), input_name="localization", state=InputStatus.VALID,
        last_valid_stamp=stamp,
    ))
    snapshot = corridor_map()
    snapshot.header.stamp = stamp
    explorer.receive_map(snapshot)
    assert explorer.command("start", Trigger.Request(), Trigger.Response()).success
    explorer.update()
    assert explorer.mission.state == MissionStatus.TARGET_SELECTED
    return explorer, clock


@pytest.mark.parametrize("early_stamp", ["header", "acquisition"])
def test_early_healthy_localization_does_not_withdraw_fresh_target(active_explorer, early_stamp):
    explorer, clock = active_explorer
    target_id = explorer.mission.target_id
    header = explorer.header()
    sample_stamp = header.stamp
    next_tick = Time(nanoseconds=clock["ros"] + 20_000_000).to_msg()
    if early_stamp == "header":
        header.stamp = next_tick
    else:
        sample_stamp = next_tick
    update = InputStatus(
        header=header, input_name="localization", state=InputStatus.VALID, last_valid_stamp=sample_stamp,
    )
    explorer.receive_health(update)
    explorer.update()
    assert explorer.mission.state == MissionStatus.TARGET_SELECTED
    assert explorer.mission.target_id == target_id

    clock["ros"] += 20_000_000
    explorer.update()
    assert explorer.health[0] == update
    assert explorer.mission.target_id == target_id


@pytest.mark.parametrize(("clock_name", "detail"), [
    ("ros", "localization health report expired on the ROS clock"),
    ("steady", "localization health report exceeded the receipt timeout"),
])
def test_early_health_does_not_extend_previous_report(active_explorer, monkeypatch, clock_name, detail):
    explorer, clock = active_explorer
    status = []
    monkeypatch.setattr(explorer, "publish_status", status.append)
    future = explorer.header()
    future.stamp = Time(nanoseconds=clock["ros"] + 2 * explorer.max_age).to_msg()
    explorer.receive_health(InputStatus(
        header=future, input_name="localization", state=InputStatus.VALID,
        last_valid_stamp=future.stamp,
    ))
    clock[clock_name] += explorer.max_age + 1
    pose = explorer.pose[0]
    pose.header = explorer.header()
    explorer.receive_pose(pose)
    latest = corridor_map()
    latest.revision += 1
    latest.header.stamp = pose.header.stamp
    explorer.receive_map(latest)
    explorer.update()
    assert explorer.mission.state == MissionStatus.PAUSED
    assert explorer.mission.target_id == 0
    assert status[-1] == detail


def test_invalid_localization_cancels_pending_healthy_report(active_explorer, monkeypatch):
    explorer, clock = active_explorer
    status = []
    monkeypatch.setattr(explorer, "publish_status", status.append)
    future = explorer.header()
    future.stamp = Time(nanoseconds=clock["ros"] + 20_000_000).to_msg()
    explorer.receive_health(InputStatus(
        header=future, input_name="localization", state=InputStatus.VALID,
        last_valid_stamp=future.stamp,
    ))
    invalid = InputStatus(
        header=explorer.header(), input_name="localization", state=InputStatus.INVALID,
        detail="pose relay rejected the sample",
    )
    explorer.receive_health(invalid)
    explorer.update()
    assert explorer.mission.state == MissionStatus.PAUSED
    assert explorer.mission.target_id == 0
    assert status[-1] == "localization health is invalid (pose relay rejected the sample)"

    clock["ros"] += 20_000_000
    explorer.update()
    assert explorer.health[0] == invalid
    assert explorer.mission.state == MissionStatus.PAUSED


def pose_at(explorer, nanoseconds):
    pose = PoseWithCovarianceStamped(header=explorer.header())
    pose.header.stamp = Time(nanoseconds=nanoseconds).to_msg()
    pose.pose.pose.position = Point(x=2.25, y=3.5, z=3.5)
    pose.pose.pose.orientation.w = 1.0
    return pose


def test_early_pose_preserves_the_active_target_until_the_clock_catches_up(active_explorer):
    explorer, clock = active_explorer
    old_pose = explorer.pose
    target_id = explorer.mission.target_id
    next_tick = clock["ros"] + 20_000_000
    future = pose_at(explorer, next_tick)
    clock["steady"] += 5_000_000
    explorer.receive_pose(future)
    explorer.update()
    assert explorer.mission.state == MissionStatus.TARGET_SELECTED
    assert explorer.pose == old_pose
    assert explorer.mission.target_id == target_id

    received_at = clock["steady"]
    clock["ros"] = next_tick
    clock["steady"] += 15_000_000
    explorer.update()
    assert explorer.pose == (future, received_at)
    assert explorer.mission.target_id == target_id


def test_early_pose_cannot_extend_the_previous_poses_receipt_timeout(active_explorer, monkeypatch):
    explorer, clock = active_explorer
    status = []
    monkeypatch.setattr(explorer, "publish_status", status.append)
    clock["steady"] += explorer.max_age + 1
    stamp = explorer.header().stamp
    explorer.receive_health(InputStatus(
        header=explorer.header(), input_name="localization", state=InputStatus.VALID,
        last_valid_stamp=stamp,
    ))
    latest = corridor_map()
    latest.revision += 1
    latest.header.stamp = stamp
    explorer.receive_map(latest)
    explorer.receive_pose(pose_at(explorer, clock["ros"] + 20_000_000))
    explorer.update()
    assert explorer.mission.state == MissionStatus.PAUSED
    assert explorer.mission.target_id == 0
    assert status[-1] == "localization pose exceeded the receipt timeout"


@pytest.mark.parametrize("problem", ["wrong frame", "uncertainty", "too far ahead"])
def test_unusable_pose_cancels_the_queued_update(active_explorer, problem):
    explorer, clock = active_explorer
    explorer.receive_pose(pose_at(explorer, clock["ros"] + 10_000_000))
    offset = 51_000_000 if problem == "too far ahead" else 20_000_000
    rejected = pose_at(explorer, clock["ros"] + offset)
    if problem == "wrong frame":
        rejected.header.frame_id = "other_frame"
    elif problem == "uncertainty":
        rejected.pose.covariance[0] = 4.0
    explorer.receive_pose(rejected)
    explorer.update()
    assert explorer.mission.state == MissionStatus.PAUSED
    assert explorer.mission.target_id == 0

    clock["ros"] += 10_000_000
    explorer.update()
    assert explorer.pose[0] == rejected
    assert explorer.mission.state == MissionStatus.PAUSED


def test_clock_reset_discards_an_early_pose(active_explorer):
    explorer, clock = active_explorer
    explorer.receive_pose(pose_at(explorer, clock["ros"] + 20_000_000))
    explorer.reset_epoch(None)
    clock["ros"] += 20_000_000
    explorer.update()
    assert explorer.pose is None
    assert explorer.pending_pose is None
    assert explorer.mission.state == MissionStatus.PAUSED
