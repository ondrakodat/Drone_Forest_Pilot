"""Build a test-only occupancy snapshot from the same boxes as the Gazebo course."""

import json
from itertools import product
from math import ceil, floor
from pathlib import Path

SPATIAL_CHECKS = ("course-climb", "course-descend", "course-under", "course-blocked", "course-chain")
FOREST_CHECKS = ("forest-slalom", "forest-switchback")
COURSE_CHECKS = (*SPATIAL_CHECKS, "course-east", "course-west", "course-speed", *FOREST_CHECKS)
TRACED_CHECKS = ("course-chain", *FOREST_CHECKS)


def scenario_for(check):
    if check == "course-speed":
        return "speed_track"
    return check.replace("-", "_") if check in FOREST_CHECKS else "flight_course"


def load_course(path=None, *, scenario="flight_course"):
    if path is None:
        filename = {"speed_track": "speed_track.json", "flight_course": "flight_course.json"}.get(
            scenario, "prepared_forest.json")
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


def speed_profile(t):
    """100 m straight in 20 s, with smooth eight-second ramps around a four-second cruise."""
    speed = 30 / 3.6
    if not 0 <= t <= 20:
        raise ValueError("speed track time outside the planned leg")
    if 8 <= t <= 12:
        return speed * (t - 4), speed, 0.0
    u = min(t, 20 - t) / 8
    distance = speed * 8 * (u**3 - u**4 / 2)
    velocity = speed * u**2 * (3 - 2 * u)
    acceleration = speed * 6 * u * (1 - u) / 8
    if t > 12:
        return 100 - distance, velocity, -acceleration
    return distance, velocity, acceleration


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
