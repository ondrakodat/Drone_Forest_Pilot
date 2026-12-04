"""Geometry shared by Gazebo trees and the prepared test occupancy maps."""

from math import cos, sin


def branches(index, radius, height):
    for level, fraction in enumerate((0.55, 0.77), start=1):
        length = 0.85 + radius * (3 - level)
        yaw = index * 2.4 + (level - 1) * 2.0
        width = radius * 0.65
        center = 0.44 * length * cos(yaw), 0.44 * length * sin(yaw), height * fraction
        yield center, (length, width, width), -0.3, yaw


def tree_bounds(index, x, y, radius, height):
    """Enclose the cylinder and each tilted branch in conservative axis-aligned boxes."""
    yield (x, y, height / 2), (2 * radius, 2 * radius, height)
    for (dx, dy, z), (length, width, depth), pitch, yaw in branches(index, radius, height):
        cy, sy, cp, sp = abs(cos(yaw)), abs(sin(yaw)), abs(cos(pitch)), abs(sin(pitch))
        sizes = (
            cy * cp * length + sy * width + cy * sp * depth,
            sy * cp * length + cy * width + sy * sp * depth,
            sp * length + cp * depth,
        )
        # Cover the decimal rounding of SDF collision poses at voxel boundaries.
        yield (x + dx, y + dy, z), tuple(size + 0.00002 for size in sizes)
