"""Read validated XYZ layouts and publish compact ROS point clouds."""

import numpy as np
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2

FLOAT_FIELDS = {PointField.FLOAT32: "f4", PointField.FLOAT64: "f8"}


def read_xyz(cloud):
    if (cloud.width == 0 or cloud.height == 0 or cloud.point_step == 0
            or cloud.row_step < cloud.width * cloud.point_step
            or len(cloud.data) != cloud.row_step * cloud.height):
        raise ValueError("invalid point cloud dimensions, strides or data length")
    coordinates = []
    used = set()
    byte_order = ">" if cloud.is_bigendian else "<"
    for axis in "xyz":
        fields = [field for field in cloud.fields if field.name == axis]
        if len(fields) != 1 or fields[0].count != 1 or fields[0].datatype not in FLOAT_FIELDS:
            raise ValueError(f"expected one scalar floating-point {axis} field")
        field = fields[0]
        dtype = np.dtype(byte_order + FLOAT_FIELDS[field.datatype])
        end = field.offset + dtype.itemsize
        occupied = set(range(field.offset, end))
        if end > cloud.point_step or used & occupied:
            raise ValueError("XYZ fields overlap or exceed the point stride")
        used.update(occupied)
        coordinates.append(np.ndarray(
            (cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
            strides=(cloud.row_step, cloud.point_step), offset=field.offset,
        ))
    return np.stack(coordinates, axis=-1).reshape(-1, 3)


def xyz_cloud(header, points):
    cloud = point_cloud2.create_cloud_xyz32(header, np.asarray(points, dtype=np.float32))
    cloud.is_dense = True
    return cloud
