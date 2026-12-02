"""Prepare sparse occupancy products for repeated ROS publication."""

from array import array
from itertools import product

from geometry_msgs.msg import Point, Vector3
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from forestpilot_interfaces.msg import OccupancyVoxel
from forestpilot_mapping.snapshot import CellState


def point(x, y, z):
    return Point(x=x, y=y, z=z)


def bounds_points(geometry):
    limits = [(lower, lower + count * geometry.resolution) for lower, count in zip(geometry.origin, geometry.size)]
    points = []
    for axes in product((0, 1), repeat=3):
        for axis in range(3):
            if axes[axis] == 0:
                start = [bounds[side] for bounds, side in zip(limits, axes)]
                end = start.copy()
                end[axis] = limits[axis][1]
                points.extend([point(*start), point(*end)])
    return points


class MapProducts:
    """Keep voxel payloads private to the publisher and stamp each outgoing revision."""

    def __init__(self, mapping, level):
        self.mapping = mapping
        self.level = level
        self._states = None
        self._entries = {}
        self._bounds = bounds_points(mapping.geometry)

    def prepare(self):
        cells = self.mapping.cells
        if cells == self._states:
            return

        geometry = self.mapping.geometry
        nx, ny, _ = geometry.size
        entries = {}
        free, occupied = [], []
        layer = array("b", [-1]) * (nx * ny)
        for index, state in cells.items():
            entry = self._entries.get(index)
            if entry is None:
                entry = OccupancyVoxel(index=index, state=int(state)), point(*geometry.center(index))
            elif entry[0].state != state:
                entry = OccupancyVoxel(index=index, state=int(state)), entry[1]
            entries[index] = entry
            hit = state == CellState.OCCUPIED
            (occupied if hit else free).append(entry[1])
            x, y, z = index
            if z == self.level:
                layer[y * nx + x] = 100 if hit else 0

        self._voxels = [entries[index][0] for index in sorted(entries)]
        self._free = free
        self._occupied = occupied
        self._layer = layer
        self._entries = entries
        self._states = cells.copy()

    def snapshot(self, header, revision):
        return self.mapping.snapshot(header, revision, voxels=self._voxels)

    def markers(self, header):
        resolution = self.mapping.geometry.resolution
        width = Vector3(x=resolution, y=resolution, z=resolution)
        free = Marker(
            header=header, ns="free", type=Marker.CUBE_LIST, scale=width, points=self._free,
            action=Marker.ADD if self._free else Marker.DELETE,
            color=ColorRGBA(r=0.16, g=0.72, b=0.80, a=0.12),
        )
        occupied = Marker(
            header=header, ns="occupied", type=Marker.CUBE_LIST, scale=width, points=self._occupied,
            action=Marker.ADD if self._occupied else Marker.DELETE,
            color=ColorRGBA(r=1.0, g=0.57, b=0.20, a=0.92),
        )
        edges = Marker(
            header=header, ns="bounds", type=Marker.LINE_LIST, points=self._bounds,
            scale=Vector3(x=0.035), color=ColorRGBA(r=0.5, g=0.59, b=0.66, a=0.7),
        )
        return MarkerArray(markers=[free, occupied, edges])

    def slice(self, header):
        geometry = self.mapping.geometry
        result = OccupancyGrid(header=header, data=self._layer)
        result.info.resolution = geometry.resolution
        result.info.width, result.info.height = geometry.size[:2]
        result.info.origin.position = point(geometry.origin[0], geometry.origin[1], geometry.center((0, 0, self.level))[2])
        result.info.origin.orientation.w = 1.0
        return result
