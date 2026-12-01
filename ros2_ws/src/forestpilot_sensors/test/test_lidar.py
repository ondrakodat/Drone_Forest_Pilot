from math import sqrt
from struct import pack

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, Transform, TransformStamped, Vector3
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, ExtrapolationException

from forestpilot_sensors.lidar import filter_xyz, read_xyz, target_cloud


def organized_cloud():
    fields = [
        PointField(name="x", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=8, datatype=PointField.FLOAT64, count=1),
        PointField(name="z", offset=16, datatype=PointField.FLOAT32, count=1),
    ]
    first = pack(">Ifdf", 0, 1, 2, 3) + pack(">Ifdf", 0, float("nan"), 0, 0) + b"pad"
    second = pack(">Ifdf", 0, 0, 0, 0) + pack(">Ifdf", 0, -3, 5, 0) + b"pad"
    return PointCloud2(
        width=2, height=2, fields=fields, is_bigendian=True,
        point_step=20, row_step=43, data=first + second, is_dense=True,
    )


def test_read_and_filter_big_endian_padded_organized_cloud():
    points = read_xyz(organized_cloud())
    np.testing.assert_equal(points, [[1, 2, 3], [np.nan, 0, 0], [0, 0, 0], [-3, 5, 0]])
    np.testing.assert_equal(filter_xyz(points, 0.2, 5, 1), [[1, 2, 3]])
    np.testing.assert_equal(filter_xyz(points, 0.2, 10, 2), [[1, 2, 3]])


def test_rejects_bad_row_step_duplicate_fields_and_overlapping_coordinates():
    cloud = organized_cloud()
    cloud.row_step = 39
    with pytest.raises(ValueError, match="dimensions"):
        read_xyz(cloud)
    cloud.row_step = 43
    cloud.fields.append(cloud.fields[0])
    with pytest.raises(ValueError, match="scalar floating-point x"):
        read_xyz(cloud)
    cloud.fields.pop()
    cloud.fields[1].offset = 4
    with pytest.raises(ValueError, match="overlap"):
        read_xyz(cloud)


def test_transform_uses_scan_time_preserves_stamp_and_rotates_coordinates():
    buffer = Buffer()
    transform = TransformStamped(
        header=Header(frame_id="base_link", stamp=Time(sec=1)), child_frame_id="lidar_link",
        transform=Transform(
            translation=Vector3(x=1.0), rotation=Quaternion(z=sqrt(0.5), w=sqrt(0.5)),
        ),
    )
    buffer.set_transform(transform, "test")
    scan = Header(frame_id="lidar_link", stamp=Time(sec=2))
    points = np.array([[1.0, 0.0, 2.0]])
    with pytest.raises(ExtrapolationException):
        target_cloud(buffer, "base_link", scan, points)
    transform.header.stamp = Time(sec=3)
    transform.transform.translation.x = 3.0
    buffer.set_transform(transform, "test")
    result = target_cloud(buffer, "base_link", scan, points)
    assert result.header.frame_id == "base_link"
    assert result.header.stamp == scan.stamp
    assert result.is_dense
    np.testing.assert_allclose(point_cloud2.read_points_numpy(result), [[2, 1, 2]])
