"""Replay deterministic depth clouds and report per-update time and occupancy digest."""

import argparse
from hashlib import sha256
from struct import Struct
from time import perf_counter_ns

import numpy as np

from forestpilot_mapping.grid import SparseOccupancyGrid
from forestpilot_mapping.snapshot import GridGeometry

POINTS = 12_736
MAX_FREE_RAYS = 384
VOXEL = Struct("<IIII")
COUNT = Struct("<I")


def observations(count):
    """Generate an open corridor bounded by a ground plane, trees and a back wall."""
    random = np.random.default_rng(42)
    for frame in range(count):
        origin = np.array([0.13 + 0.09 * np.sin(frame * 0.2), 0.07 * np.cos(frame * 0.3), 1.25])
        side = random.uniform(-0.74, 0.74, POINTS)
        height = random.uniform(-0.54, 0.48, POINTS)
        distance = np.where(height < 0.16, 11.6 - origin[0], 20.0)
        ground = np.full(POINTS, np.inf)
        np.divide(0.04 - origin[2], height, out=ground, where=height < 0)
        distance = np.minimum(distance, ground)
        for trunk_x, trunk_y, radius in ((4.8, 0.9, 0.34), (6.2, -1.7, 0.31), (8.4, 2.8, 0.41)):
            depth = trunk_x - origin[0]
            hits = (np.abs(origin[1] + depth * side - trunk_y) <= radius) & (origin[2] + depth * height <= 3.8)
            distance[hits] = np.minimum(distance[hits], depth)
        ends = origin + distance[:, None] * np.column_stack((np.ones(POINTS), side, height))
        yield tuple(origin), ends


def replay(updates):
    grid = SparseOccupancyGrid(GridGeometry((-18.0, -18.0, -2.0), (90, 90, 25), 0.4))
    digest = sha256()
    timings = []
    for index, (origin, endpoints) in enumerate(observations(updates + 4)):
        start = perf_counter_ns()
        accepted = grid.integrate(origin, endpoints, MAX_FREE_RAYS)
        duration_ms = (perf_counter_ns() - start) / 1e6
        if not accepted:
            raise RuntimeError(f"generated observation {index} was rejected")
        if index >= 4:
            timings.append(duration_ms)
        digest.update(COUNT.pack(len(grid.cells)))
        for cell, state in sorted(grid.cells.items()):
            digest.update(VOXEL.pack(*cell, int(state)))
    median, p95 = np.percentile(timings, (50, 95))
    print(f"VOXEL_TIMING: updates={updates} points={POINTS} rays={MAX_FREE_RAYS} "
          f"median_ms={median:.3f} p95_ms={p95:.3f} "
          f"observed_voxels={len(grid.cells)} sha256={digest.hexdigest()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--updates", type=int, default=40)
    args = parser.parse_args()
    if args.updates < 2:
        parser.error("--updates requires at least two measured scans")
    replay(args.updates)


if __name__ == "__main__":
    main()
