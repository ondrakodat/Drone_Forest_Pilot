"""Conservative ray updates in the bounded sparse occupancy grid."""

from math import inf

import numpy as np
from geometry_msgs.msg import Point

from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_mapping._voxel_rays import integrate as integrate_voxel_rays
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
        observation = self.prepare_observation(origin, endpoints, max_free_rays)
        if observation is None:
            return False
        self.integrate_observations([observation])
        return True

    def prepare_observation(self, origin, endpoints, max_free_rays):
        """Normalize a registered cloud and sample its free rays."""
        if self.geometry.point_index(origin) is None:
            return None
        start = self.geometry.grid_point(origin)
        with np.errstate(over="ignore", invalid="ignore"):
            ends = (endpoints - np.asarray(self.geometry.origin)) / self.geometry.resolution
        ends = ends[np.isfinite(ends).all(axis=1) & np.any(ends != start, axis=1)]
        if not len(ends):
            return None
        ends = np.ascontiguousarray(ends, dtype=np.float64)
        count = min(max_free_rays, len(ends))
        sampled = np.linspace(0, len(ends) - 1, num=count, dtype=int)
        return start, ends, ends[sampled]

    def integrate_observations(self, observations):
        """Record all simultaneous hits before carving rays from their respective origins."""
        options = (self.geometry.size, self.cells, CellState.FREE, CellState.OCCUPIED)
        if len(observations) == 1:
            start, ends, rays = observations[0]
            integrate_voxel_rays(start, ends, rays, *options)
        elif observations:
            empty = np.empty((0, 3), dtype=np.float64)
            hits = np.concatenate([ends for _, ends, _ in observations])
            integrate_voxel_rays(observations[0][0], hits, empty, *options)
            for start, _, rays in observations:
                integrate_voxel_rays(start, empty, rays, *options)

    def snapshot(self, header, revision):
        xyz = self.geometry.origin
        return OccupancyGrid3D(
            header=header, revision=revision, resolution=self.geometry.resolution,
            origin=Point(x=xyz[0], y=xyz[1], z=xyz[2]), size=self.geometry.size,
            voxels=[OccupancyVoxel(index=index, state=int(state)) for index, state in sorted(self.cells.items())],
        )
