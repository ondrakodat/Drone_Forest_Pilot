"""Time deterministic frontier searches and optionally verify an older implementation."""

import argparse
from dataclasses import asdict
import importlib.util
from itertools import product
import json
from statistics import median
import sys
from time import perf_counter, process_time

from forestpilot_exploration import frontiers
from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_mapping.snapshot import OccupancySnapshot


def load_reference(path, name="reference_frontiers"):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ValueError(f"expected a Python source file: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def scene_message(variant):
    message = OccupancyGrid3D(resolution=0.4, size=(90, 90, 25), revision=variant)
    message.header.frame_id = "odom"
    message.header.stamp.sec = 1
    for x, y, z in product(range(8, 63), range(9, 64), range(7)):
        obstacle = (x > 34 and 14 + variant <= y < 20 + variant) or (x in (18, 19) and 38 <= y < 52)
        state = OccupancyVoxel.OCCUPIED if obstacle or z == 0 else OccupancyVoxel.FREE
        message.voxels.append(OccupancyVoxel(index=(x, y, z), state=state))
    return message


STARTS = (((20, 23, 3), 0.1), ((24, 27, 3), -1.5), ((30, 43, 3), 3.1), ((45, 28, 4), -2.0))


def report(samples):
    print(json.dumps({
        name: {"samples": len(times), "median_ms": round(median(times), 3), "max_ms": round(max(times), 3)}
        for name, times in samples.items()
    }))


def benchmark_same_cells(reference_path):
    from math import cos, sin

    import rclpy
    from geometry_msgs.msg import Point, PoseWithCovarianceStamped
    from rclpy.time import Time
    from std_srvs.srv import Trigger
    from forestpilot_exploration import node
    from forestpilot_interfaces.msg import InputStatus

    reference = load_reference(reference_path, "reference_explorer")
    modules = (reference, node)
    samples = {module.__name__: [] for module in modules}
    ros_time = Time(seconds=1)
    steady_time = Time(seconds=3)
    rclpy.init()
    try:
        for variant in range(1, 4):
            message = scene_message(variant)
            geometry = OccupancySnapshot(message)
            for index, (cell, heading) in enumerate(STARTS):
                results = []
                ordered_modules = modules if index % 2 == 0 else reversed(modules)
                for module in ordered_modules:
                    frontiers.frontier_geometry.cache_clear()
                    explorer = module.FrontierExplorer()
                    try:
                        explorer.get_clock().now = lambda: ros_time
                        explorer.steady.now = lambda: steady_time
                        explorer.settings = frontiers.SearchSettings(
                            max_search_cells=160, max_groups=12, max_viewpoints=12,
                            max_visibility_cells=16, max_observation_distance_m=0.6,
                        )
                        pose = PoseWithCovarianceStamped(header=explorer.header())
                        pose.pose.pose.position = Point(x=geometry.center(cell)[0],
                                                        y=geometry.center(cell)[1], z=geometry.center(cell)[2])
                        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = sin(heading / 2), cos(heading / 2)
                        explorer.receive_pose(pose)
                        explorer.receive_health(InputStatus(
                            header=explorer.header(), input_name="localization", state=InputStatus.VALID,
                            last_valid_stamp=pose.header.stamp,
                        ))
                        message.revision = variant
                        explorer.receive_map(message)
                        assert explorer.command("start", Trigger.Request(), Trigger.Response()).success
                        explorer.update()
                        target = explorer.mission.target_id
                        if not target:
                            raise RuntimeError(f"no observation for scene {variant}, start {cell}")

                        choices = []
                        for _ in range(3):
                            message.revision += 1
                            started = perf_counter()
                            explorer.receive_map(message)
                            samples[module.__name__].append((perf_counter() - started) * 1000)
                            if explorer.mission.target_id != target or explorer.selected_revision != message.revision:
                                raise RuntimeError(f"target changed on an identical revision in scene {variant}")
                            choices.append(asdict(explorer.selection))
                        results.append(choices)
                    finally:
                        explorer.destroy_node()
                if results[0] != results[-1]:
                    raise RuntimeError(f"observation outputs differ for scene {variant}, start {cell}")
    finally:
        rclpy.shutdown()
    report(samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    reference = parser.add_mutually_exclusive_group()
    reference.add_argument("--reference", help="local frontiers.py source to compare with the installed package")
    reference.add_argument("--explorer-reference", help="local node.py source to benchmark on identical map revisions")
    args = parser.parse_args()
    if args.explorer_reference:
        benchmark_same_cells(args.explorer_reference)
        return
    modules = (load_reference(args.reference), frontiers) if args.reference else (frontiers,)
    samples = {module.__name__: [] for module in modules}
    cpu = {module.__name__: [] for module in modules}
    for variant in range(1, 4):
        snapshot = OccupancySnapshot(scene_message(variant))
        for index, (cell, heading) in enumerate(STARTS):
            results = []
            start = snapshot.center(cell)
            ordered_modules = modules if index % 2 == 0 else reversed(modules)
            for module in ordered_modules:
                module.frontier_geometry.cache_clear()
                settings = module.SearchSettings()
                cpu_start = process_time()
                started = perf_counter()
                result = module.choose_observation(snapshot, start, 0.45, settings, heading=heading)
                samples[module.__name__].append((perf_counter() - started) * 1000)
                cpu[module.__name__].append((process_time() - cpu_start) * 1000)
                if result.observation is None:
                    raise RuntimeError(f"no observation for scene {variant}, start {cell}")
                results.append(asdict(result))
            if results[0] != results[-1]:
                raise RuntimeError(f"frontier search outputs differ for scene {variant}, start {cell}")
    report({**samples, **{name + ".cpu": times for name, times in cpu.items()}})


if __name__ == "__main__":
    main()
