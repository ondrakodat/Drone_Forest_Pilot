"""Validate and query the sparse occupancy snapshot exchanged by ROS nodes."""

from enum import IntEnum
from math import isfinite
from numbers import Integral

from forestpilot_health.relay import stamp_ns
from forestpilot_interfaces.msg import OccupancyVoxel


class CellState(IntEnum):
    UNKNOWN = 0
    FREE = OccupancyVoxel.FREE
    OCCUPIED = OccupancyVoxel.OCCUPIED
    OUT_OF_BOUNDS = 3


def face_neighbors(cell):
    x, y, z = cell
    return ((x - 1, y, z), (x + 1, y, z), (x, y - 1, z), (x, y + 1, z), (x, y, z - 1), (x, y, z + 1))


class GridGeometry:
    def __init__(self, origin, size, resolution):
        self.origin = tuple(origin)
        self.size = tuple(size)
        self.resolution = resolution
        if (len(self.origin) != 3 or len(self.size) != 3
                or not isfinite(resolution) or resolution <= 0
                or not all(isinstance(count, Integral) and 0 < count <= 0xFFFFFFFF for count in self.size)):
            raise ValueError("occupancy snapshot requires positive finite resolution and grid size")
        if not all(
            isfinite(origin) and isfinite(origin + count * self.resolution)
            and origin + self.resolution > origin
            for origin, count in zip(self.origin, self.size)
        ):
            raise ValueError("occupancy bounds are non-finite or resolution is too small for the origin")

    def in_bounds(self, index):
        return len(index) == len(self.size) and all(
            isinstance(axis, Integral) and 0 <= axis < count for axis, count in zip(index, self.size)
        )

    def grid_point(self, point):
        return tuple((axis - origin) / self.resolution for axis, origin in zip(point, self.origin))

    def center(self, index):
        return tuple(origin + (axis + 0.5) * self.resolution for axis, origin in zip(index, self.origin))

    def point_index(self, point):
        relative = self.grid_point(point)
        if len(relative) == 3 and all(0 <= axis < count for axis, count in zip(relative, self.size)):
            return tuple(int(axis) for axis in relative)
        return None


class OccupancySnapshot(GridGeometry):
    def __init__(self, msg):
        super().__init__((msg.origin.x, msg.origin.y, msg.origin.z), msg.size, msg.resolution)
        self.stamp = stamp_ns(msg.header.stamp)
        self.frame = msg.header.frame_id
        self.revision = msg.revision
        zero_stamp_reset = msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0 and not msg.voxels
        if not self.frame or (self.stamp <= 0 and not zero_stamp_reset) or self.revision == 0:
            raise ValueError("occupancy snapshot requires a frame, valid stamp and nonzero revision")
        self._cells = {}
        for voxel in msg.voxels:
            index = tuple(voxel.index)
            if not self.in_bounds(index) or index in self._cells:
                raise ValueError(f"duplicate or out-of-bounds voxel {index}")
            if voxel.state not in (CellState.FREE, CellState.OCCUPIED):
                raise ValueError(f"invalid state for voxel {index}")
            self._cells[index] = CellState(voxel.state)

    def cell_state(self, index):
        index = tuple(index)
        if not self.in_bounds(index):
            return CellState.OUT_OF_BOUNDS
        return self._cells.get(index, CellState.UNKNOWN)

    @property
    def observed_count(self):
        return len(self._cells)

    def indices(self, state):
        return (index for index, value in self._cells.items() if value == state)

    def same_cells(self, other):
        return (self.frame, self.origin, self.size, self.resolution, self._cells) == (
            other.frame, other.origin, other.size, other.resolution, other._cells,
        )

    def point_state(self, point):
        index = self.point_index((point.x, point.y, point.z))
        return CellState.OUT_OF_BOUNDS if index is None else self.cell_state(index)
