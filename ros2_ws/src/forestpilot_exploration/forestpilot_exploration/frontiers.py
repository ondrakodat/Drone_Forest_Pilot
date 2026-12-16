"""Detect, group and rank reachable observation poses for occupancy frontiers."""

from bisect import insort
from collections import deque
from dataclasses import dataclass, replace
from functools import lru_cache
from heapq import nsmallest
from itertools import chain, product, takewhile
from math import atan2, cos, dist, floor, hypot, inf, isfinite, nextafter, pi, prod, remainder, sin, tau

from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping._voxel_rays import ray_is_free
from forestpilot_mapping.clearance import swept_clearance
from forestpilot_mapping.snapshot import CellState, face_neighbors as neighbors


@dataclass(frozen=True)
class Frontier:
    cells: tuple
    center: tuple


@dataclass(frozen=True)
class Observation:
    cell: tuple
    aim: tuple
    yaw: float
    path: tuple
    distance_m: float
    gain: int | None


@dataclass(frozen=True)
class SearchResult:
    frontiers: tuple
    observation: Observation | None = None
    completed: bool = False
    unavailable: int = 0
    detail: str = ""


@dataclass(frozen=True)
class SearchSettings:
    min_cluster_cells: int = 2
    max_search_cells: int = 8000
    max_groups: int = 64
    max_viewpoints: int = 24
    max_visibility_cells: int = 40
    max_observation_distance_m: float = 0.0
    sensor_range_m: float = 8.0
    horizontal_fov_rad: float = 1.274
    vertical_fov_rad: float = 1.013
    sensor_offset_m: tuple = (0.13233, 0.0, 0.26078)
    max_voxel_checks: int = 200_000
    heading_cost_m_per_rad: float = 1.0

    def __post_init__(self):
        if min(self.min_cluster_cells, self.max_search_cells, self.max_groups, self.max_viewpoints,
               self.max_visibility_cells, self.max_voxel_checks) < 1:
            raise ValueError("frontier search limits must be positive")
        if not isfinite(self.max_observation_distance_m) or self.max_observation_distance_m < 0:
            raise ValueError("maximum observation distance must be finite and nonnegative")
        if not isfinite(self.heading_cost_m_per_rad) or self.heading_cost_m_per_rad < 0:
            raise ValueError("heading cost must be finite and nonnegative")
        if not (isfinite(self.sensor_range_m) and self.sensor_range_m > 0
                and 0 < self.horizontal_fov_rad < pi and 0 < self.vertical_fov_rad < pi):
            raise ValueError("expected a finite positive visibility range and field of view below pi")
        if len(self.sensor_offset_m) != 3 or not all(isfinite(value) for value in self.sensor_offset_m):
            raise ValueError("sensor_offset_m must contain three finite coordinates")


def frontier_groups(snapshot, free):
    unknown_faces = {}
    for cell in free:
        adjacent = [neighbor for neighbor in neighbors(cell)
                    if neighbor not in free and snapshot.cell_state(neighbor) == CellState.UNKNOWN]
        if adjacent:
            unknown_faces[cell] = tuple(adjacent)

    ungrouped = set(unknown_faces)
    groups = []
    for seed in sorted(unknown_faces):
        if seed not in ungrouped:
            continue
        ungrouped.remove(seed)
        queue = deque([seed])
        members = []
        while queue:
            cell = queue.popleft()
            members.append(cell)
            adjacent = ungrouped.intersection(neighbors(cell))
            ungrouped.difference_update(adjacent)
            queue.extend(sorted(adjacent))
        center = tuple(sum(axis) / len(members) for axis in zip(*(snapshot.center(cell) for cell in members)))
        groups.append(Frontier(tuple(sorted(members)), center))
    return tuple(groups), unknown_faces


@lru_cache(maxsize=1)
def frontier_geometry(snapshot):
    """Reuse map-only work between exploration ticks on the same snapshot."""
    free = frozenset(snapshot.indices(CellState.FREE))
    groups, faces = frontier_groups(snapshot, free)
    return free, groups, faces


def reachable_centers(snapshot, free, start, padding, settings):
    parents, distances = {}, {}
    for _ in _walk_centers(snapshot, free, start, padding, settings, parents, distances):
        pass
    return parents, distances


def _walk_centers(snapshot, free, start, padding, settings, parents, distances):
    """Populate paths in travel order, pausing when ranking needs no more cells."""
    start_cell = snapshot.point_index(start)
    radius = floor(nextafter(padding / snapshot.resolution + 0.5, inf))
    if start_cell is None or any(i - radius < 0 or i + radius >= size
                                 for i, size in zip(start_cell, snapshot.size)):
        return
    cube = product(*(range(i - radius, i + radius + 1) for i in start_cell))
    if not all(index in free for index in cube):
        return
    start_center = snapshot.center(start_cell)
    if swept_clearance(snapshot, (start, start_center), padding, settings.max_voxel_checks).code != CheckClearance.Response.CLEAR:
        return

    parents[start_cell] = None
    distances[start_cell] = dist(start, start_center)
    yield start_cell
    # Only the entering face is new. Out-of-map indices are never in free.
    span = range(-radius, radius + 1)
    faces = []
    for axis in range(3):
        for offset in (-radius, radius):
            ranges = [span, span, span]
            ranges[axis] = (offset,)
            faces.append(tuple(product(*ranges)))
    blocked = set()
    queue = deque([start_cell])
    while queue and len(parents) < settings.max_search_cells:
        cell = queue.popleft()
        for direction, neighbor in enumerate(neighbors(cell)):
            if neighbor in parents or neighbor in blocked:
                continue
            x, y, z = neighbor
            for dx, dy, dz in faces[direction]:
                if (x + dx, y + dy, z + dz) not in free:
                    blocked.add(neighbor)
                    break
            else:
                parents[neighbor] = cell
                distances[neighbor] = distances[cell] + snapshot.resolution
                queue.append(neighbor)
                yield neighbor
                if len(parents) >= settings.max_search_cells:
                    return


def viewing_pose(station, target, settings):
    yaw = atan2(target[1] - station[1], target[0] - station[0])
    dx, dy, dz = settings.sensor_offset_m
    sensor = (station[0] + cos(yaw) * dx - sin(yaw) * dy,
              station[1] + sin(yaw) * dx + cos(yaw) * dy, station[2] + dz)
    return yaw, sensor


def in_view(sensor, yaw, target, settings):
    dx, dy, dz = (end - origin for end, origin in zip(target, sensor))
    forward = dx * cos(yaw) + dy * sin(yaw)
    side = -dx * sin(yaw) + dy * cos(yaw)
    return (forward > 0 and hypot(dx, dy, dz) <= settings.sensor_range_m
            and abs(atan2(side, forward)) <= settings.horizontal_fov_rad / 2
            and abs(atan2(dz, forward)) <= settings.vertical_fov_rad / 2)


def gain_from(snapshot, free, faces, cells, sensor, yaw, settings):
    if snapshot.point_index(sensor) not in free:
        return 0
    origin = snapshot.grid_point(sensor)
    visible_unknown = set()
    stride = (len(cells) + settings.max_visibility_cells - 1) // settings.max_visibility_cells
    for cell in cells[::stride]:
        target = snapshot.center(cell)
        if not in_view(sensor, yaw, target, settings):
            continue
        if ray_is_free(origin, snapshot.grid_point(target), snapshot.size, free):
            visible_unknown.update(neighbor for neighbor in faces[cell]
                                   if in_view(sensor, yaw, snapshot.center(neighbor), settings))
    return len(visible_unknown)


def recover_path(snapshot, parents, start, goal):
    reversed_path = []
    cell = goal
    while cell is not None:
        reversed_path.append(snapshot.center(cell))
        cell = parents[cell]
    route = tuple(reversed(reversed_path))
    return route if route[0] == start else (start,) + route


def closest_views(stations, distances, target, settings, view_cost):
    best = []
    for cell, station in stations:
        # Allowed centers retain breadth-first order. Travel is a lower bound
        # on the score, including heading cost and sensor-to-target distance.
        if len(best) == settings.max_viewpoints and distances[cell] > best[-1][0]:
            break
        yaw, sensor = viewing_pose(station, target, settings)
        if in_view(sensor, yaw, target, settings):
            cost = view_cost(cell, yaw)
            insort(best, (cost + 0.25 * dist(sensor, target), cell, yaw, sensor, cost))
            if len(best) > settings.max_viewpoints:
                best.pop()
    return best


def choose_observation(snapshot, start, padding, settings, excluded=(), preferred=None, *,
                       navigating=False, heading=None, geometry=None):
    free, groups, faces = frontier_geometry(snapshot) if geometry is None else geometry
    if not groups and snapshot.observed_count == prod(snapshot.size):
        return SearchResult(groups, completed=True, detail="all voxels in the bounded map have been observed")

    distance_limit = settings.max_observation_distance_m
    if navigating and distance_limit > 0 and preferred is not None and preferred.cell not in excluded:
        target = preferred.path[-1]
        distance = dist(start, target)
        route = start, target
        if (distance <= distance_limit and snapshot.center(preferred.cell) == target
                and swept_clearance(snapshot, route, padding, settings.max_voxel_checks).code
                == CheckClearance.Response.CLEAR):
            observation = replace(preferred, path=route, distance_m=distance, gain=None)
            return SearchResult(groups, observation=observation, detail="continuing the active observation pose")

    candidates = [group for group in groups if len(group.cells) >= settings.min_cluster_cells]
    if not candidates:
        return SearchResult(groups, unavailable=len(groups), detail="no qualified frontier while unknown space remains")
    parents, distances = {}, {}
    walk = _walk_centers(snapshot, free, start, padding, settings, parents, distances)
    first = next(walk, None)
    if first is None:
        return SearchResult(groups, unavailable=len(groups), detail="current vehicle envelope lacks an observed free connection")
    candidates = nsmallest(settings.max_groups, candidates,
                           key=lambda group: (dist(group.center, start), -len(group.cells), group.center))

    def rank_views(stations, travel_distances, path_to):
        retained = None
        if preferred is not None and preferred.cell not in excluded:
            retained = next((point for cell, point in stations() if cell == preferred.cell), None)

        def view_cost(cell, yaw):
            travel = travel_distances[cell]
            if heading is None or settings.heading_cost_m_per_rad == 0:
                return travel
            return travel + settings.heading_cost_m_per_rad * abs(remainder(yaw - heading, tau))

        ranked = []
        for group_index, group in enumerate(candidates):
            views = [(1, cell, yaw, sensor, cost) for _, cell, yaw, sensor, cost in
                     closest_views(stations(), travel_distances, group.center, settings, view_cost)]
            if retained is not None and retained == preferred.path[-1]:
                yaw, sensor = viewing_pose(retained, preferred.aim, settings)
                views.append((0, preferred.cell, yaw, sensor, view_cost(preferred.cell, yaw)))
            for priority, cell, yaw, sensor, cost in views:
                gain = gain_from(snapshot, free, faces, group.cells, sensor, yaw, settings)
                if gain:
                    ranked.append((priority, -gain / (1 + cost), travel_distances[cell], cell, group_index, yaw, gain))

        best = None
        viable_groups = set()
        for priority, _, travel, cell, index, yaw, gain in sorted(ranked):
            if index in viable_groups:
                continue
            route = path_to(cell)
            if route is None:
                continue
            viable_groups.add(index)
            if best is None:
                aim = preferred.aim if priority == 0 else candidates[index].center
                best = Observation(cell, aim, yaw, route, travel, gain)
        return best, viable_groups

    def verified_path(cell):
        route = recover_path(snapshot, parents, start, cell)
        if swept_clearance(snapshot, route, padding, settings.max_voxel_checks).code == CheckClearance.Response.CLEAR:
            return route
        return None

    allowed = {}
    pending = chain((first,), walk)
    bounded = takewhile(lambda cell: distances[cell] <= distance_limit, pending) if distance_limit else pending

    def grid_stations():
        # Replay the prefix used by earlier groups before extending the same BFS.
        yield from allowed.items()
        for cell in bounded:
            if cell not in excluded:
                allowed[cell] = snapshot.center(cell)
                yield cell, allowed[cell]

    best, viable_groups = rank_views(grid_stations, distances, verified_path)
    if best is None and distance_limit > 0:
        # A short direct path can fit the distance limit even if the grid route is longer.
        for _ in pending:
            pass
        shortcuts = []
        for cell, grid_distance in distances.items():
            if cell in excluded or grid_distance <= distance_limit:
                continue
            station = snapshot.center(cell)
            travel = dist(start, station)
            if travel <= distance_limit:
                shortcuts.append((travel, cell, station))
        # closest_views uses travel order for its lower bound.
        direct_distances = {}
        direct_stations = {}
        for travel, cell, station in sorted(shortcuts):
            if swept_clearance(snapshot, (start, station), padding, settings.max_voxel_checks).code == (
                CheckClearance.Response.CLEAR
            ):
                direct_distances[cell] = travel
                direct_stations[cell] = station
        if direct_stations:
            best, viable_groups = rank_views(direct_stations.items, direct_distances, lambda cell: (start, direct_stations[cell]))

    unavailable = len(groups) - len(viable_groups)
    detail = "selected a verified observation pose" if best else "no reachable frontier viewpoint within the search limits"
    return SearchResult(groups, observation=best, unavailable=unavailable, detail=detail)
