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


class OccupancySnapshot:
    def __init__(self, msg):
        self.stamp = stamp_ns(msg.header.stamp)
        self.frame = msg.header.frame_id
        self.revision = msg.revision
        self.resolution = msg.resolution
        self.origin = (msg.origin.x, msg.origin.y, msg.origin.z)
        self.size = tuple(msg.size)
        if not self.frame or self.stamp <= 0 or self.revision == 0:
            raise ValueError("occupancy snapshot requires a frame, stamp and nonzero revision")
        if not isfinite(self.resolution) or self.resolution <= 0 or not all(self.size):
            raise ValueError("occupancy snapshot requires positive finite resolution and grid size")
        if not all(
            isfinite(origin) and isfinite(origin + count * self.resolution)
            and origin + self.resolution > origin
            for origin, count in zip(self.origin, self.size)
        ):
            raise ValueError("occupancy bounds are non-finite or resolution is too small for the origin")

        self._cells = {}
        for voxel in msg.voxels:
            index = tuple(voxel.index)
            if not self.in_bounds(index) or index in self._cells:
                raise ValueError(f"duplicate or out-of-bounds voxel {index}")
            if voxel.state not in (CellState.FREE, CellState.OCCUPIED):
                raise ValueError(f"invalid state for voxel {index}")
            self._cells[index] = CellState(voxel.state)

    def in_bounds(self, index):
        return len(index) == len(self.size) and all(
            isinstance(axis, Integral) and 0 <= axis < count for axis, count in zip(index, self.size)
        )

    def cell_state(self, index):
        index = tuple(index)
        if not self.in_bounds(index):
            return CellState.OUT_OF_BOUNDS
        return self._cells.get(index, CellState.UNKNOWN)

    def point_state(self, point):
        relative = tuple(
            (axis - origin) / self.resolution for axis, origin in zip(
                (point.x, point.y, point.z), self.origin
            )
        )
        if not all(0 <= axis < count for axis, count in zip(relative, self.size)):
            return CellState.OUT_OF_BOUNDS
        return self.cell_state(int(axis) for axis in relative)
