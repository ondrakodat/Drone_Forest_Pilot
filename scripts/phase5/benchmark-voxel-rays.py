"""Replay deterministic sensor clouds and report per-update time and occupancy digest."""

import argparse
from hashlib import sha256
from struct import Struct
from time import perf_counter_ns

import numpy as np

from forestpilot_mapping.grid import SparseOccupancyGrid
from forestpilot_mapping.snapshot import GridGeometry

POINTS = 12_736
MAX_FREE_RAYS = 384
LIDAR_MAX_FREE_RAYS = 192
LIDAR_HORIZONTAL = 181
LIDAR_VERTICAL = 13
VOXEL = Struct("<IIII")
COUNT = Struct("<I")


def observations(count):
    """Generate an open corridor bounded by a ground plane, trees and a back wall."""
    random = np.random.default_rng(42)
    for frame in range(count):
        origin = np.array([0.13 + 0.09 * np.sin(frame * 0.2), 0.07 * np.cos(frame * 0.3), 1.25])
        side = random.uniform(-0.74, 0.74, POINTS)
        height = random.uniform(-0.54, 0.48, POINTS)
        distance = corridor_distances(origin, side, height)
        ends = origin + distance[:, None] * np.column_stack((np.ones(POINTS), side, height))
        yield tuple(origin), ends


def corridor_distances(origin, side, height):
    distance = np.where(height < 0.16, 11.6 - origin[0], 20.0)
    ground = np.full(height.shape, np.inf)
    np.divide(0.04 - origin[2], height, out=ground, where=height < 0)
    distance = np.minimum(distance, ground)
    for trunk_x, trunk_y, radius in ((4.8, 0.9, 0.34), (6.2, -1.7, 0.31), (8.4, 2.8, 0.41)):
        depth = trunk_x - origin[0]
        hits = (np.abs(origin[1] + depth * side - trunk_y) <= radius) & (origin[2] + depth * height <= 3.8)
        distance[hits] = np.minimum(distance[hits], depth)
    return distance


def lidar_geometry():
    azimuth, elevation = np.meshgrid(np.linspace(-0.9, 0.9, LIDAR_HORIZONTAL),
                                     np.linspace(-0.22, 0.22, LIDAR_VERTICAL))
    longitudinal = np.cos(elevation.ravel()) * np.cos(azimuth.ravel())
    side = np.tan(azimuth.ravel())
    height = np.sin(elevation.ravel()) / longitudinal
    return longitudinal, side, height


def lidar_observation(depth_origin, geometry):
    origin = np.asarray(depth_origin) + (0.02767, 0.0, 0.07922)
    longitudinal, side, height = geometry
    distance = corridor_distances(origin, side, height)
    valid = (distance / longitudinal) < 20.0
    endpoints = origin + distance[valid, None] * np.column_stack((np.ones(valid.sum()), side[valid], height[valid]))
    return tuple(origin), endpoints


def replay(updates, with_lidar):
    grid = SparseOccupancyGrid(GridGeometry((-18.0, -18.0, -2.0), (90, 90, 25), 0.4))
    digest = sha256()
    ordered_digest = sha256()
    timings = []
    lidar = lidar_geometry() if with_lidar else None
    for index, (origin, endpoints) in enumerate(observations(updates + 4)):
        observation = lidar_observation(origin, lidar) if with_lidar else None
        start = perf_counter_ns()
        if observation is None:
            accepted = grid.integrate(origin, endpoints, MAX_FREE_RAYS)
        else:
            depth = grid.prepare_observation(origin, endpoints, MAX_FREE_RAYS)
            extra = grid.prepare_observation(*observation, LIDAR_MAX_FREE_RAYS)
            accepted = depth is not None and extra is not None
            if accepted:
                grid.integrate_observations([depth, extra])
        duration_ms = (perf_counter_ns() - start) / 1e6
        if not accepted:
            raise RuntimeError(f"generated observation {index} was rejected")
        if index >= 4:
            timings.append(duration_ms)
        count = COUNT.pack(len(grid.cells))
        ordered_digest.update(count)
        for cell, state in grid.cells.items():
            ordered_digest.update(VOXEL.pack(*cell, int(state)))
        digest.update(count)
        for cell, state in sorted(grid.cells.items()):
            digest.update(VOXEL.pack(*cell, int(state)))
    median, p95 = np.percentile(timings, (50, 95))
    lidar_beams = LIDAR_HORIZONTAL * LIDAR_VERTICAL if with_lidar else 0
    max_rays = MAX_FREE_RAYS + (LIDAR_MAX_FREE_RAYS if with_lidar else 0)
    print(f"VOXEL_TIMING: updates={updates} depth_points={POINTS} lidar_beams={lidar_beams} rays={max_rays} "
          f"median_ms={median:.3f} p95_ms={p95:.3f} "
          f"observed_voxels={len(grid.cells)} sha256={digest.hexdigest()} ordered_sha256={ordered_digest.hexdigest()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--updates", type=int, default=40)
    parser.add_argument("--with-lidar", action="store_true", help="Include deterministic returns from a second sensor origin")
    args = parser.parse_args()
    if args.updates < 2:
        parser.error("--updates requires at least two measured scans")
    replay(args.updates, args.with_lidar)


if __name__ == "__main__":
    main()
