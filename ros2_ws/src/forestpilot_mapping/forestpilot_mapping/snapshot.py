"""Validate and query the sparse occupancy snapshot exchanged by ROS nodes."""

from enum import IntEnum
from math import isfinite
from numbers import Integral

import numpy as np
from builtin_interfaces.msg import Time

from forestpilot_health.relay import stamp_ns
from forestpilot_interfaces.msg import OccupancyVoxel
from forestpilot_mapping_transport import SerializedOccupancy, decode_occupancy


class CellState(IntEnum):
    UNKNOWN = 0
    FREE = OccupancyVoxel.FREE
    OCCUPIED = OccupancyVoxel.OCCUPIED
    OUT_OF_BOUNDS = 3


def occupancy_message(data):
    return decode_occupancy(data) if isinstance(data, bytes) else data


def face_neighbors(cell):
    x, y, z = cell
    return ((x - 1, y, z), (x + 1, y, z), (x, y - 1, z), (x, y + 1, z), (x, y, z - 1), (x, y, z + 1))


class GridGeometry:
    def __init__(self, origin, size, resolution):
        self.origin = tuple(origin)
        dimensions = tuple(size)
        self.resolution = resolution
        if (len(self.origin) != 3 or len(dimensions) != 3
                or not isfinite(resolution) or resolution <= 0
                or not all(isinstance(count, Integral) and 0 < count <= 0xFFFFFFFF for count in dimensions)):
            raise ValueError("occupancy snapshot requires positive finite resolution and grid size")
        self.size = tuple(int(count) for count in dimensions)
        if not all(
            isfinite(origin) and isfinite(origin + count * self.resolution)
            and origin + self.resolution > origin
            for origin, count in zip(self.origin, self.size)
        ):
            raise ValueError("occupancy bounds are non-finite or resolution is too small for the origin")

    def in_bounds(self, index):
        if len(index) != 3:
            return False
        x, y, z = index
        if type(x) is not int or type(y) is not int or type(z) is not int:
            if not all(isinstance(axis, Integral) for axis in (x, y, z)):
                return False
        width, depth, height = self.size
        return bool(0 <= x < width and 0 <= y < depth and 0 <= z < height)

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
        native = isinstance(msg, SerializedOccupancy)
        if native:
            origin = msg.origin
            sec, nanosec = msg.stamp
            stamp = Time(sec=sec, nanosec=nanosec)
            self.frame = msg.frame
            count = msg.voxel_count
        else:
            origin = (msg.origin.x, msg.origin.y, msg.origin.z)
            stamp = msg.header.stamp
            self.frame = msg.header.frame_id
            count = len(msg.voxels)
        super().__init__(origin, msg.size, msg.resolution)
        self.stamp = stamp_ns(stamp)
        self.revision = msg.revision
        zero_stamp_reset = stamp.sec == 0 and stamp.nanosec == 0 and count == 0
        if not self.frame or (self.stamp <= 0 and not zero_stamp_reset) or self.revision == 0:
            raise ValueError("occupancy snapshot requires a frame, valid stamp and nonzero revision")
        if native:
            self._cells = msg.observed_cells(CellState.FREE, CellState.OCCUPIED)
            return
        self._cells = {}
        for voxel in msg.voxels:
            raw_index = voxel.index
            # ROS fixed uint32 arrays can yield Python integers without retaining NumPy scalars.
            if type(raw_index) is np.ndarray and raw_index.dtype == np.uint32:
                raw_index = raw_index.tolist()
            index = tuple(raw_index)
            if not self.in_bounds(index) or index in self._cells:
                raise ValueError(f"duplicate or out-of-bounds voxel {index}")
            if voxel.state == CellState.FREE:
                state = CellState.FREE
            elif voxel.state == CellState.OCCUPIED:
                state = CellState.OCCUPIED
            else:
                raise ValueError(f"invalid state for voxel {index}")
            self._cells[index] = state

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
