"""Build a test-only occupancy snapshot from the same boxes as the Gazebo course."""

import json
from itertools import product
from math import ceil, floor
from pathlib import Path

SPATIAL_CHECKS = ("course-climb", "course-descend", "course-under", "course-blocked", "course-chain")
FOREST_CHECKS = ("forest-slalom", "forest-switchback")
COURSE_CHECKS = (*SPATIAL_CHECKS, "course-east", "course-west", *FOREST_CHECKS)
TRACED_CHECKS = ("course-chain", *FOREST_CHECKS)


def scenario_for(check):
    return check.replace("-", "_") if check in FOREST_CHECKS else "flight_course"


def load_course(path=None, *, scenario="flight_course"):
    if path is None:
        filename = "flight_course.json" if scenario == "flight_course" else "prepared_forest.json"
        path = Path("/simulation/scenarios") / filename
    return json.loads(path.read_text(encoding="utf-8"))[scenario]


def occupied_cells(layout):
    grid = layout["test_map"]
    origin, size, resolution = grid["origin"], grid["size"], grid["resolution"]
    boxes = list(layout.get("elevated_boxes", ()))
    if layout["trees"]:
        from tree_geometry import tree_bounds

        for index, tree in enumerate(layout["trees"], start=1):
            boxes.extend({"center": center, "size": size} for center, size in tree_bounds(index, *tree))
    for x, y, length, width, height, yaw in layout["obstacles"]:
        if yaw != 0:
            raise ValueError("the prepared course only supports axis-aligned boxes")
        boxes.append({"center": (x, y, height / 2), "size": (length, width, height)})
    occupied = set()
    for box in boxes:
        # Include every voxel with positive-volume overlap, ignoring numerical noise on faces.
        spans = [
            range(max(0, floor((center - width / 2 - offset) / resolution + 1e-9)),
                  min(count, ceil((center + width / 2 - offset) / resolution - 1e-9)))
            for center, width, offset, count in zip(box["center"], box["size"], origin, size)
        ]
        occupied.update(product(*spans))
    return occupied


def endpoint(route, start):
    if "offset_xyz" in route:
        return tuple(position + delta for position, delta in zip(start, route["offset_xyz"]))
    x, y = route["end_xy"]
    return float(x), float(y), route.get("end_z", start[2] + route.get("delta_z", 0.0))


def occupancy_message(layout, revision):
    from geometry_msgs.msg import Point
    from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel

    grid = layout["test_map"]
    occupied = occupied_cells(layout)
    return OccupancyGrid3D(
        revision=revision, resolution=grid["resolution"], size=grid["size"],
        origin=Point(x=float(grid["origin"][0]), y=float(grid["origin"][1]), z=float(grid["origin"][2])),
        voxels=[OccupancyVoxel(index=cell, state=OccupancyVoxel.OCCUPIED if cell in occupied else OccupancyVoxel.FREE)
                for cell in product(*(range(dimension) for dimension in grid["size"]))],
    )
