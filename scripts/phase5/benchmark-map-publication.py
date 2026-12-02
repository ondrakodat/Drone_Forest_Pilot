"""Measure map product construction and ROS serialization for a reproducible sparse grid."""

import argparse
from hashlib import sha256
import json
from struct import Struct
from time import perf_counter_ns
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from forestpilot_interfaces.msg import OccupancyGrid3D
from forestpilot_mapping.node import OccupancyMapper
from forestpilot_mapping.snapshot import CellState

SIZE = (90, 90, 25)
LENGTH = Struct("<I")
PRODUCTS = {"snapshot": OccupancyGrid3D, "markers": MarkerArray, "slice": OccupancyGrid}


def benchmark(probe, voxel_count, updates):
    mapping = probe.mapping
    random = np.random.default_rng(42)
    samples = random.choice(np.prod(SIZE), size=voxel_count + 8 * (updates + 4), replace=False)
    indices = list(zip(*(axis.tolist() for axis in np.unravel_index(samples, SIZE))))
    mapping.cells.update((index, CellState.OCCUPIED if n % 3 == 0 else CellState.FREE)
                         for n, index in enumerate(indices[:voxel_count]))
    header = Header(frame_id="odom")
    header.stamp.sec = 1
    measurements = {name: [] for name in (*PRODUCTS, "total")}
    digest = sha256()

    def publisher(name):
        def capture(message):
            built = perf_counter_ns()
            serialized = message if isinstance(message, bytes) else serialize_message(message)
            finished = perf_counter_ns()
            measurements[name].append(((built - probe.last) / 1e6, (finished - built) / 1e6))
            messages.append((PRODUCTS[name], serialized))
            probe.last = perf_counter_ns()

        return SimpleNamespace(publish=capture)

    for name in PRODUCTS:
        setattr(probe, name, publisher(name))

    with patch("forestpilot_mapping.node.time_ns", return_value=0):
        for update in range(updates + 4):
            if update % 2 == 0:
                # Alternate unchanged revisions with new and newly occupied voxels.
                for index in indices[voxel_count + 8 * update:voxel_count + 8 * (update + 1)]:
                    mapping.cells[index] = CellState.FREE
                for index in indices[update:update + 8]:
                    mapping.cells[index] = CellState.OCCUPIED
            header.stamp.nanosec = update + 1
            messages = []
            start = probe.last = perf_counter_ns()
            probe.publish_map(header)
            measurements["total"].append((perf_counter_ns() - start) / 1e6)
            # CDR alignment padding can differ across identical ROS messages.
            for kind, serialized in messages:
                fields = message_to_ordereddict(deserialize_message(serialized, kind))
                canonical = json.dumps(fields, separators=(",", ":"), allow_nan=False).encode()
                digest.update(LENGTH.pack(len(canonical)))
                digest.update(canonical)

    print(f"PUBLICATION: updates={updates} initial_voxels={voxel_count} "
          f"final_voxels={len(mapping.cells)} sha256={digest.hexdigest()}")
    for name in PRODUCTS:
        (build_median, serialize_median), (build_p95, serialize_p95) = np.percentile(
            measurements[name][4:], (50, 95), axis=0,
        )
        print(f"{name}: before publish median {build_median:.3f}, p95 {build_p95:.3f} ms; "
              f"rclpy serialization median {serialize_median:.3f}, p95 {serialize_p95:.3f} ms")
    median, p95 = np.percentile(measurements["total"][4:], (50, 95))
    print(f"total: median {median:.3f}, p95 {p95:.3f} ms")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--voxels", type=int, default=1600)
    parser.add_argument("--updates", type=int, default=40)
    args = parser.parse_args()
    if args.updates < 2:
        parser.error("--updates requires at least two measured revisions")
    if not args.updates + 8 <= args.voxels <= np.prod(SIZE) - 8 * (args.updates + 4):
        parser.error("--voxels must leave room for the observed and new cells in each update")
    rclpy.init(args=[])
    node = OccupancyMapper()
    try:
        benchmark(node, args.voxels, args.updates)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
