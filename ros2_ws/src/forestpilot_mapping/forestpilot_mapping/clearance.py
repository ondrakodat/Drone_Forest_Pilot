"""Conservative geometric queries against sparse occupancy voxels."""

from dataclasses import dataclass
from itertools import product
from math import floor, hypot, inf, isfinite, nextafter, prod

from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.snapshot import CellState


@dataclass(frozen=True)
class CollisionResult:
    code: int
    detail: str
    checked_cells: int = 0


def vehicle_padding(dimensions, margin, uncertainty):
    """Return the half-width of a cube enclosing the padded body at any attitude."""
    if len(dimensions) != 3 or not all(isfinite(axis) and axis > 0 for axis in dimensions):
        raise ValueError("vehicle_dimensions_m requires three finite positive dimensions")
    if not all(isfinite(value) and value >= 0 for value in (margin, uncertainty)):
        raise ValueError("safety_margin_m and uncertainty_m must be finite and nonnegative")
    padding = hypot(*(axis / 2 for axis in dimensions)) + margin + uncertainty
    if not isfinite(padding):
        raise ValueError("inflated vehicle dimensions are too large")
    return padding


def intersects_box(start, end, lower, upper):
    """Test a closed segment against a closed axis-aligned box."""
    entry, exit = 0.0, 1.0
    for origin, target, low, high in zip(start, end, lower, upper):
        delta = target - origin
        if delta == 0:
            if origin < low or origin > high:
                return False
            continue
        first = (low - origin) / delta
        second = (high - origin) / delta
        entry = max(entry, nextafter(min(first, second), -inf))
        exit = min(exit, nextafter(max(first, second), inf))
        if entry > exit:
            return False
    return True


def swept_clearance(snapshot, positions, padding_m, max_cells):
    """Check every segment's swept volume with a bounded number of voxel queries."""
    response = CheckClearance.Response
    if not isfinite(padding_m) or padding_m < 0 or max_cells <= 0:
        return CollisionResult(response.INVALID_CANDIDATE, "invalid clearance padding or voxel budget")
    points = tuple(positions)
    if not points or not all(len(point) == 3 and all(isfinite(axis) for axis in point) for point in points):
        return CollisionResult(response.INVALID_CANDIDATE, "missing or non-finite path positions")

    padding = nextafter(padding_m / snapshot.resolution, inf)
    unknown = None
    checked = 0
    free_bounds = None
    for segment, (source, target) in enumerate(zip(points, points[1:] or points)):
        start, end = snapshot.grid_point(source), snapshot.grid_point(target)
        low = tuple(nextafter(min(a, b) - padding, -inf) for a, b in zip(start, end))
        high = tuple(nextafter(max(a, b) + padding, inf) for a, b in zip(start, end))
        if not all(0 < lo <= hi < count for lo, hi, count in zip(low, high, snapshot.size)):
            return CollisionResult(response.OUT_OF_BOUNDS, f"segment {segment} touches the map boundary or exterior", checked)

        ranges = tuple(range(floor(lo), floor(hi) + 1) for lo, hi in zip(low, high))
        volume = prod(map(len, ranges))
        if volume > max_cells - checked:
            return CollisionResult(response.INVALID_CANDIDATE, f"segment {segment} exceeds the voxel check budget", checked)
        if ranges == free_bounds:
            checked += volume
            continue

        all_free = True
        for index in product(*ranges):
            checked += 1
            state = snapshot.cell_state(index)
            if state == CellState.FREE:
                continue
            all_free = False
            if state == CellState.UNKNOWN and unknown is not None:
                continue
            lower = tuple(nextafter(axis - padding, -inf) for axis in index)
            upper = tuple(nextafter(axis + 1 + padding, inf) for axis in index)
            if intersects_box(start, end, lower, upper):
                if state == CellState.OCCUPIED:
                    return CollisionResult(response.OCCUPIED, f"segment {segment} intersects occupied voxel {index}", checked)
                unknown = f"segment {segment} intersects unknown voxel {index}"
        # A wholly free bounding box also clears later segments with the same bounds.
        free_bounds = ranges if all_free else None

    if unknown is not None:
        return CollisionResult(response.UNKNOWN, unknown, checked)
    return CollisionResult(response.CLEAR, "all swept voxels are observed free", checked)
