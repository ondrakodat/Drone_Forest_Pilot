"""Measure conversion and clearance queries on a localized ROS occupancy map."""

import argparse
from hashlib import sha256
from itertools import product
from struct import Struct
from time import perf_counter_ns
from tracemalloc import get_traced_memory, start, stop

from geometry_msgs.msg import Point
import numpy as np

from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.clearance import swept_clearance, vehicle_padding
from forestpilot_mapping.snapshot import CellState, OccupancySnapshot


SIZE = (90, 90, 25)
PATH = ((0.0, 0.0, 2.0), (0.30, 0.0, 2.0))
PADDING = vehicle_padding((0.66, 0.66, 0.72), 0.10, 0.05)
HIT = (45, 45, 10)
VOXEL = Struct("<IIIB")


def occupancy(voxel_count):
    corridor = list(product(range(42, 50), range(42, 50), range(7, 15)))
    corridor_ids = np.ravel_multi_index(np.asarray(corridor).T, SIZE)
    remaining = np.setdiff1d(np.arange(np.prod(SIZE)), corridor_ids)
    random = np.random.default_rng(42)
    extra_ids = random.choice(remaining, size=voxel_count - len(corridor), replace=False)
    extra = zip(*(axis.tolist() for axis in np.unravel_index(extra_ids, SIZE)))
    cells = {key: OccupancyVoxel.FREE for key in corridor}
    cells.update((key, OccupancyVoxel.OCCUPIED if index % 3 == 0 else OccupancyVoxel.FREE)
                 for index, key in enumerate(extra))
    message = OccupancyGrid3D(
        origin=Point(x=-18.0, y=-18.0, z=-2.0), resolution=0.4, size=SIZE, revision=1,
        voxels=[OccupancyVoxel(index=key, state=state) for key, state in sorted(cells.items())],
    )
    message.header.frame_id = "odom"
    message.header.stamp.sec = 1
    return message


def percentiles(name, timings):
    median, p95 = np.percentile(timings, (50, 95))
    print(f"{name}: median_ms={median:.3f} p95_ms={p95:.3f}")


def benchmark(voxel_count, updates):
    message = occupancy(voxel_count)
    conversions, queries = [], []
    for update in range(updates + 4):
        message.revision = update + 1
        begin = perf_counter_ns()
        snapshot = OccupancySnapshot(message)
        converted = perf_counter_ns()
        clear = swept_clearance(snapshot, PATH, PADDING, 200_000)
        queried = perf_counter_ns()
        assert clear.code == CheckClearance.Response.CLEAR
        if update >= 4:
            conversions.append((converted - begin) / 1e6)
            queries.append((queried - converted) / 1e6)

    start()
    measured = OccupancySnapshot(message)
    retained, peak = get_traced_memory()
    stop()
    assert measured.observed_count == voxel_count

    digest = sha256()
    for state in (CellState.FREE, CellState.OCCUPIED):
        for key in snapshot.indices(state):
            digest.update(VOXEL.pack(*key, int(state)))
    hit = next(voxel for voxel in message.voxels if tuple(voxel.index) == HIT)
    hit.state = OccupancyVoxel.OCCUPIED
    blocked = swept_clearance(OccupancySnapshot(message), PATH, PADDING, 200_000)
    message.voxels.remove(hit)
    unknown = swept_clearance(OccupancySnapshot(message), PATH, PADDING, 200_000)
    assert blocked.code == CheckClearance.Response.OCCUPIED
    assert unknown.code == CheckClearance.Response.UNKNOWN
    for result in (clear, blocked, unknown):
        digest.update(repr((result.code, result.detail, result.checked_cells)).encode())

    print(f"SNAPSHOT: voxels={voxel_count} updates={updates} sha256={digest.hexdigest()}")
    percentiles("construct", conversions)
    percentiles("swept_clearance", queries)
    print(f"python_memory: retained_kib={retained / 1024:.1f} peak_kib={peak / 1024:.1f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--voxels", type=int, default=18_152)
    parser.add_argument("--updates", type=int, default=60)
    args = parser.parse_args()
    if not 512 <= args.voxels <= np.prod(SIZE) or args.updates < 2:
        parser.error("--voxels must be between 512 and the map capacity, and --updates must be at least 2")
    benchmark(args.voxels, args.updates)


if __name__ == "__main__":
    main()
