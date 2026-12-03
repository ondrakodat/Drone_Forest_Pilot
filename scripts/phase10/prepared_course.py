"""Build a test-only occupancy snapshot from the same boxes as the Gazebo course."""

import json
from itertools import product
from math import ceil, floor
from pathlib import Path

COURSE_CHECKS = ("course-east", "course-west", "course-blocked")


def load_course(path=Path("/flight-course.json")):
    return json.loads(path.read_text(encoding="utf-8"))["flight_course"]


def occupied_cells(layout):
    grid = layout["test_map"]
    origin, size, resolution = grid["origin"], grid["size"], grid["resolution"]
    if layout["trees"]:
        raise ValueError("the prepared course only supports axis-aligned boxes")
    occupied = set()
    for x, y, length, width, height, yaw in layout["obstacles"]:
        if yaw != 0:
            raise ValueError("the prepared course only supports axis-aligned boxes")
        lower = x - length / 2, y - width / 2, 0
        upper = x + length / 2, y + width / 2, height
        # Include every voxel with positive-volume overlap, ignoring numerical noise on faces.
        spans = [
            range(max(0, floor((lo - offset) / resolution + 1e-9)),
                  min(count, ceil((hi - offset) / resolution - 1e-9)))
            for lo, hi, offset, count in zip(lower, upper, origin, size)
        ]
        occupied.update(product(*spans))
    return occupied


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
