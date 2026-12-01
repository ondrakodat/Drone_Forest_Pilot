"""Publish compact XYZ point clouds using the ROS message helpers."""

import numpy as np
from sensor_msgs_py import point_cloud2


def xyz_cloud(header, points):
    cloud = point_cloud2.create_cloud_xyz32(header, np.asarray(points, dtype=np.float32))
    cloud.is_dense = True
    return cloud
