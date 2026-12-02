from itertools import product
from math import dist

from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import swept_clearance
from forestpilot_mapping.snapshot import OccupancySnapshot
from forestpilot_planning.global_path import plan_route


def grid(size=(9, 7, 7), *, occupied=(), unknown=()):
    message = OccupancyGrid3D(resolution=1.0, size=size, revision=2)
    message.header.frame_id = "odom"
    message.header.stamp.sec = 1
    for cell in product(*(range(width) for width in size)):
        if cell in unknown:
            continue
        state = OccupancyVoxel.OCCUPIED if cell in occupied else OccupancyVoxel.FREE
        message.voxels.append(OccupancyVoxel(index=cell, state=state))
    return OccupancySnapshot(message)


def test_astar_climbs_through_gap_and_preserves_exact_endpoints():
    wall = {(4, y, z) for y, z in product(range(7), repeat=2) if z != 4}
    snapshot = grid(occupied=wall)
    start, goal = (2.4, 3.5, 2.5), (6.6, 3.5, 2.5)
    route = plan_route(snapshot, start, goal, 0.3, 500, 20_000)
    assert route.expanded > 0
    assert route.points[0] == start and route.points[-1] == goal
    assert (4.5, 3.5, 4.5) in route.points
    assert abs(sum(dist(a, b) for a, b in zip(route.points, route.points[1:])) - 8.2) < 1e-10
    assert swept_clearance(snapshot, route.points, 0.3, 20_000).code == CheckClearance.Response.CLEAR


def test_astar_refuses_unknown_wall_and_gap_too_small_for_clearance():
    wall = {(4, y, z) for y, z in product(range(7), repeat=2)}
    start, goal = (2.5, 3.5, 2.5), (6.5, 3.5, 2.5)
    assert not plan_route(grid(unknown=wall), start, goal, 0.1, 500, 20_000).points
    opening = (4, 3, 2)
    assert plan_route(grid(occupied=wall - {opening}), start, goal, 0.49, 500, 20_000).points
    assert not plan_route(grid(occupied=wall - {opening}), start, goal, 0.5, 500, 20_000).points


def test_direct_route_and_search_budget():
    start, goal = (2.5, 3.5, 2.5), (6.5, 3.5, 2.5)
    assert plan_route(grid(), start, goal, 0.2, 1, 200).points == (start, goal)
    snapshot = grid(occupied={(4, 3, 2)})
    limited = plan_route(snapshot, start, goal, 0.2, 1, 200)
    assert not limited.points and "expansion limit" in limited.detail
    limited = plan_route(snapshot, start, goal, 0.2, 500, 5)
    assert not limited.points and "budget" in limited.detail
    assert not plan_route(snapshot, start, (4.5, 3.5, 2.5), 0.2, 500, 200).points


def test_direct_only_mode_rejects_an_obstacle_that_the_explorer_can_route_around():
    start, goal = (2.5, 3.5, 2.5), (6.5, 3.5, 2.5)
    snapshot = grid(occupied={(4, 3, 2)})
    assert plan_route(snapshot, start, goal, 0.2, 500, 20_000).points
    direct = plan_route(snapshot, start, goal, 0.2, 500, 20_000, allow_detour=False)
    assert not direct.points and "intersects occupied" in direct.detail
