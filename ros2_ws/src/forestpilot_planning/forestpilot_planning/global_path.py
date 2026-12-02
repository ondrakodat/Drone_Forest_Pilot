"""Bounded A* over known-free, face-connected 3D voxels."""

from dataclasses import dataclass
from heapq import heappop, heappush
from math import inf, isfinite

from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import swept_clearance
from forestpilot_mapping.snapshot import CellState, face_neighbors

RESULT = CheckClearance.Response


@dataclass(frozen=True)
class Route:
    points: tuple
    detail: str
    expanded: int = 0


def plan_route(snapshot, start, goal, padding, max_expansions, max_voxel_checks, *, allow_detour=True):
    start, goal = tuple(start), tuple(goal)
    if not all(len(point) == 3 and all(isfinite(axis) for axis in point) for point in (start, goal)):
        return Route((), "route endpoints must be finite 3D positions")
    if not isfinite(padding) or padding < 0 or min(max_expansions, max_voxel_checks) < 1:
        raise ValueError("invalid route clearance or search limits")
    first, last = snapshot.point_index(start), snapshot.point_index(goal)
    if any(cell is None or snapshot.cell_state(cell) != CellState.FREE for cell in (first, last)):
        return Route((), "route endpoints must be in observed free voxels")

    direct = swept_clearance(snapshot, (start, goal), padding, max_voxel_checks)
    if direct.code == RESULT.CLEAR:
        return Route((start, goal) if start != goal else (start,), "direct known-free route")
    if not allow_detour:
        return Route((), f"direct route rejected: {direct.detail}")
    remaining = max_voxel_checks - direct.checked_cells
    for cell, point in ((first, start), (last, goal)):
        result = swept_clearance(snapshot, (point, snapshot.center(cell)), padding, remaining)
        remaining -= result.checked_cells
        if result.code != RESULT.CLEAR:
            return Route((), f"route endpoint cannot connect to its voxel center: {result.detail}")

    def heuristic(cell):
        return sum(abs(axis - target) for axis, target in zip(cell, last))

    queue = [(heuristic(first), 0, first)]
    costs = {first: 0}
    parents = {first: None}
    expanded = 0
    while queue and expanded < max_expansions:
        _, cost, cell = heappop(queue)
        if cost != costs[cell]:
            continue
        expanded += 1
        if cell == last:
            reversed_route = [goal]
            while cell is not None:
                reversed_route.append(snapshot.center(cell))
                cell = parents[cell]
            reversed_route.append(start)
            route = tuple(reversed(reversed_route))
            return Route(tuple(p for i, p in enumerate(route) if i == 0 or p != route[i - 1]),
                         "known-free A* route", expanded)
        for neighbor in face_neighbors(cell):
            step = cost + 1
            if step >= costs.get(neighbor, inf) or snapshot.cell_state(neighbor) != CellState.FREE:
                continue
            if remaining <= 0:
                return Route((), "A* voxel check budget exhausted", expanded)
            edge = (snapshot.center(cell), snapshot.center(neighbor))
            result = swept_clearance(snapshot, edge, padding, remaining)
            if result.code == RESULT.INVALID_CANDIDATE:
                return Route((), "A* voxel check budget exhausted", expanded)
            remaining -= result.checked_cells
            if result.code == RESULT.CLEAR:
                costs[neighbor] = step
                parents[neighbor] = cell
                heappush(queue, (step + heuristic(neighbor), step, neighbor))

    return Route((), "A* expansion limit reached" if queue else "no observed free route", expanded)
