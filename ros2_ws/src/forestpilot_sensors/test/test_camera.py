from struct import pack
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from forestpilot_sensors.camera import (
    DEPTH_FORMATS, CameraProcessor, check_calibration, check_image, depth_meters, depth_xyz, rgb_image,
)


def test_rgb_normalizes_bgr_and_removes_padding():
    image = Image(
        width=1, height=2, encoding="bgr8", step=4,
        data=bytes([1, 2, 3, 0, 4, 5, 6, 0]),
    )
    output = rgb_image(image, "camera_optical_frame")
    assert output.encoding == "rgb8"
    assert output.step == 3
    assert list(output.data) == [3, 2, 1, 6, 5, 4]
    assert output.header.frame_id == "camera_optical_frame"


def test_big_endian_padded_depth_is_metric_and_excludes_invalid_pixels():
    image = Image(
        header=Header(frame_id="depth_optical_frame"), width=3, height=2, step=8,
        encoding="16UC1", is_bigendian=1, data=pack(">8H", 3000, 0, 250, 600, 65535, 1000, 10000, 600),
    )
    check_image(image, "depth_optical_frame", DEPTH_FORMATS)
    depth = depth_meters(image, 0.2, 5)
    np.testing.assert_equal(depth, [[3, np.nan, 0.25], [np.nan, 1, np.nan]])
    points = depth_xyz(depth, (2, 4, 1, 0), 1)
    np.testing.assert_allclose(points, [[-1.5, 0, 3], [0.125, 0, 0.25], [0, 0.25, 1]])


def test_rejects_bad_image_layout_and_all_invalid_float_depth():
    image = Image(width=2, height=1, encoding="32FC1", step=4, data=pack("<f", 1))
    with pytest.raises(ValueError, match="dimensions"):
        check_image(image, "", DEPTH_FORMATS)
    image.step = 8
    image.data = pack("<2f", float("inf"), -1)
    with pytest.raises(ValueError, match="no valid measurements"):
        depth_meters(image, 0.2, 19.1)


def test_depth_projection_requires_matching_rectified_intrinsics():
    image = Image(width=12, height=10)
    info = CameraInfo(width=12, height=10, p=[8, 0, 6, 0, 0, 9, 5, 0, 0, 0, 1, 0])
    assert check_calibration(info, image) == (8, 9, 6, 5)
    info.p[3] = 0.5
    with pytest.raises(ValueError, match="rectified"):
        check_calibration(info, image)
    info.height = 9
    with pytest.raises(ValueError, match="dimensions differ"):
        check_calibration(info, image)


def test_rgb_normalizes_the_next_valid_frame_when_an_image_subscriber_matches():
    rgb = Mock()
    rgb.get_subscription_count.side_effect = [0, 1]
    observe = Mock(side_effect=lambda stamp, error, publish: publish())
    processor = SimpleNamespace(
        rgb_frame="rgb", rgb_optical_frame="optical", rgb=rgb, rgb_status=observe,
    )
    image = Image(
        header=Header(frame_id="rgb"), width=1, height=1, encoding="bgr8",
        step=3, data=bytes([1, 2, 3]),
    )
    CameraProcessor.receive_rgb(processor, image)
    rgb.publish.assert_not_called()
    assert image.encoding == "bgr8"

    CameraProcessor.receive_rgb(processor, image)
    rgb.publish.assert_called_once()
    assert observe.call_count == 2
    assert all(call.args[1] == "" for call in observe.call_args_list)
    assert rgb.publish.call_args.args[0].header.frame_id == "optical"
    assert list(rgb.publish.call_args.args[0].data) == [3, 2, 1]


def test_depth_points_and_calibration_are_identical_with_and_without_an_image_subscriber():
    depth = Mock()
    depth.get_subscription_count.side_effect = [0, 1]
    observe = Mock(side_effect=lambda stamp, error, publish: publish())
    processor = SimpleNamespace(
        depth_optical_frame="optical", minimum=0.2, maximum=5.0, stride=1,
        depth=depth, calibration=Mock(), cloud=Mock(), depth_status=observe,
    )
    image = Image(width=2, height=1, encoding="16UC1", step=4, data=pack("<2H", 1500, 0))
    info = CameraInfo(width=2, height=1, p=[2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1, 0])
    CameraProcessor.receive_depth(processor, image, info)
    depth.publish.assert_not_called()
    processor.cloud.publish.assert_called_once()
    processor.calibration.publish.assert_called_once()

    CameraProcessor.receive_depth(processor, image, info)
    depth.publish.assert_called_once()
    assert observe.call_count == 2
    assert all(call.args[1] == "" for call in observe.call_args_list)
    assert processor.cloud.publish.call_args_list[0] == processor.cloud.publish.call_args_list[1]
    assert processor.calibration.publish.call_count == 2
    output = depth.publish.call_args.args[0]
    assert output.encoding == "32FC1"
    np.testing.assert_equal(np.frombuffer(output.data, dtype="<f4"), [1.5, np.nan])
