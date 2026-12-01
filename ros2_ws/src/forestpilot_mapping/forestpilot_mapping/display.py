"""Convert a sparse occupancy grid into RViz markers and a horizontal slice."""

from itertools import product

import numpy as np
from geometry_msgs.msg import Point, Vector3
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from forestpilot_mapping.snapshot import CellState


def point(x, y, z):
    return Point(x=x, y=y, z=z)


def voxel_markers(mapping, header):
    geometry = mapping.geometry
    resolution = geometry.resolution
    width = Vector3(x=resolution, y=resolution, z=resolution)
    free = Marker(
        header=header, ns="free", type=Marker.CUBE_LIST, scale=width,
        color=ColorRGBA(r=0.16, g=0.72, b=0.80, a=0.12),
    )
    occupied = Marker(
        header=header, ns="occupied", type=Marker.CUBE_LIST, scale=width,
        color=ColorRGBA(r=1.0, g=0.57, b=0.20, a=0.92),
    )
    for index, state in mapping.cells.items():
        display = occupied if state == CellState.OCCUPIED else free
        display.points.append(point(*geometry.center(index)))
    for display in (free, occupied):
        if not display.points:
            display.action = Marker.DELETE

    edges = Marker(
        header=header, ns="bounds", type=Marker.LINE_LIST,
        scale=Vector3(x=0.035), color=ColorRGBA(r=0.5, g=0.59, b=0.66, a=0.7),
    )
    limits = [(lower, lower + count * resolution) for lower, count in zip(geometry.origin, geometry.size)]
    for axes in product((0, 1), repeat=3):
        for axis in range(3):
            if axes[axis] == 0:
                start = [bounds[side] for bounds, side in zip(limits, axes)]
                end = start.copy()
                end[axis] = limits[axis][1]
                edges.points.extend([point(*start), point(*end)])
    return MarkerArray(markers=[free, occupied, edges])


def occupancy_slice(mapping, header, level):
    geometry = mapping.geometry
    nx, ny, _ = geometry.size
    data = np.full((ny, nx), -1, dtype=np.int8)
    for (x, y, z), state in mapping.cells.items():
        if z == level:
            data[y, x] = 100 if state == CellState.OCCUPIED else 0
    result = OccupancyGrid(header=header)
    result.info.resolution = geometry.resolution
    result.info.width = nx
    result.info.height = ny
    result.info.origin.position = point(geometry.origin[0], geometry.origin[1], geometry.center((0, 0, level))[2])
    result.info.origin.orientation.w = 1.0
    result.data = data.ravel().tolist()
    return result
