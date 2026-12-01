"""Conservative ray updates in the bounded sparse occupancy grid."""

from math import inf

import numpy as np
from geometry_msgs.msg import Point

from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_mapping.snapshot import CellState


def ray_cells(start, end, size):
    """Yield the cells with a positive-length crossing before the ray endpoint."""
    index = [int(value) for value in start]
    delta = [target - origin for origin, target in zip(start, end)]
    if not any(delta):
        return
    step = [int(axis > 0) - int(axis < 0) for axis in delta]
    advance = [abs(1 / axis) if axis else inf for axis in delta]
    crossing = [
        ((cell + (direction > 0)) - origin) / axis if direction else inf
        for origin, cell, axis, direction in zip(start, index, delta, step)
    ]
    distance = 0.0
    while all(0 <= cell < count for cell, count in zip(index, size)):
        next_crossing = min(crossing)
        if min(next_crossing, 1.0) > distance + 1e-12:
            yield tuple(index)
        if next_crossing >= 1.0:
            return
        for axis, time_at_face in enumerate(crossing):
            if time_at_face <= next_crossing + 1e-12:
                index[axis] += step[axis]
                crossing[axis] += advance[axis]
        distance = next_crossing


class SparseOccupancyGrid:
    def __init__(self, geometry):
        self.geometry = geometry
        self.cells = {}

    def integrate(self, origin, endpoints, max_free_rays):
        """Apply one registered cloud, retaining hits ahead of any free evidence."""
        if self.geometry.point_index(origin) is None:
            return False
        start = self.geometry.grid_point(origin)
        with np.errstate(over="ignore", invalid="ignore"):
            ends = (endpoints - np.asarray(self.geometry.origin)) / self.geometry.resolution
        ends = ends[np.isfinite(ends).all(axis=1) & np.any(ends != start, axis=1)]
        if not len(ends):
            return False
        in_bounds = np.all((ends >= 0) & (ends < self.geometry.size), axis=1)
        hits = np.unique(ends[in_bounds].astype(np.int64), axis=0)
        self.cells.update((tuple(row.tolist()), CellState.OCCUPIED) for row in hits)

        count = min(max_free_rays, len(ends))
        for point_index in np.linspace(0, len(ends) - 1, num=count, dtype=int):
            for index in ray_cells(start, ends[point_index].tolist(), self.geometry.size):
                if self.cells.get(index) == CellState.OCCUPIED:
                    break
                self.cells.setdefault(index, CellState.FREE)
        return True

    def snapshot(self, header, revision):
        xyz = self.geometry.origin
        return OccupancyGrid3D(
            header=header, revision=revision, resolution=self.geometry.resolution,
            origin=Point(x=xyz[0], y=xyz[1], z=xyz[2]), size=self.geometry.size,
            voxels=[OccupancyVoxel(index=index, state=int(state)) for index, state in sorted(self.cells.items())],
        )
