"""Time deterministic frontier searches and optionally verify an older implementation."""

import argparse
from dataclasses import asdict
import importlib.util
from itertools import product
import json
from statistics import median
import sys
from time import perf_counter

from forestpilot_exploration import frontiers
from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_mapping.snapshot import OccupancySnapshot


def load_reference(path):
    spec = importlib.util.spec_from_file_location("reference_frontiers", path)
    if spec is None or spec.loader is None:
        raise ValueError(f"expected a Python source file: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def scene(variant):
    message = OccupancyGrid3D(resolution=0.4, size=(90, 90, 25), revision=variant)
    message.header.frame_id = "odom"
    message.header.stamp.sec = 1
    for x, y, z in product(range(8, 63), range(9, 64), range(7)):
        obstacle = (x > 34 and 14 + variant <= y < 20 + variant) or (x in (18, 19) and 38 <= y < 52)
        state = OccupancyVoxel.OCCUPIED if obstacle or z == 0 else OccupancyVoxel.FREE
        message.voxels.append(OccupancyVoxel(index=(x, y, z), state=state))
    return OccupancySnapshot(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", help="local frontiers.py source to compare with the installed package")
    args = parser.parse_args()
    modules = (load_reference(args.reference), frontiers) if args.reference else (frontiers,)
    samples = {module.__name__: [] for module in modules}
    starts = (((20, 23, 3), 0.1), ((24, 27, 3), -1.5), ((30, 43, 3), 3.1), ((45, 28, 4), -2.0))
    for variant in range(1, 4):
        snapshot = scene(variant)
        for index, (cell, heading) in enumerate(starts):
            results = []
            start = snapshot.center(cell)
            ordered_modules = modules if index % 2 == 0 else reversed(modules)
            for module in ordered_modules:
                module.frontier_geometry.cache_clear()
                settings = module.SearchSettings()
                started = perf_counter()
                result = module.choose_observation(snapshot, start, 0.45, settings, heading=heading)
                samples[module.__name__].append((perf_counter() - started) * 1000)
                if result.observation is None:
                    raise RuntimeError(f"no observation for scene {variant}, start {cell}")
                results.append(asdict(result))
            if results[0] != results[-1]:
                raise RuntimeError(f"frontier search outputs differ for scene {variant}, start {cell}")
    print(json.dumps({
        name: {"samples": len(times), "median_ms": round(median(times), 3), "max_ms": round(max(times), 3)}
        for name, times in samples.items()
    }))


if __name__ == "__main__":
    main()
