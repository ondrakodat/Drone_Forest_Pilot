"""Build a test-only occupancy snapshot from the same boxes as the Gazebo course."""

import json
from itertools import product
from math import ceil, floor
from pathlib import Path

SPATIAL_CHECKS = ("course-climb", "course-descend", "course-under", "course-blocked", "course-chain")
COURSE_CHECKS = (*SPATIAL_CHECKS, "course-east", "course-west")


def load_course(path=Path("/flight-course.json")):
    return json.loads(path.read_text(encoding="utf-8"))["flight_course"]


def occupied_cells(layout):
    grid = layout["test_map"]
    origin, size, resolution = grid["origin"], grid["size"], grid["resolution"]
    if layout["trees"]:
        raise ValueError("the prepared course only supports axis-aligned boxes")
    boxes = list(layout.get("elevated_boxes", ()))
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
