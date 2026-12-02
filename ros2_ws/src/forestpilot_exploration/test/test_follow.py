from math import hypot, pi

import pytest

from forestpilot_exploration.follow import approach


def test_approach_is_bounded_and_faces_the_target_without_changing_height():
    position, yaw = approach((2.0, 3.0, 2.5), (2.0, 10.0, 5.0), 3.0, 1.0, 0.25)
    assert position == (2.0, 4.0, 2.5)
    assert yaw == pytest.approx(pi / 2)
    position, _ = approach((0.0, 0.0, 1.0), (-3.0, -3.0, 0.0), 3.0, 10.0, 0.25)
    assert hypot(position[0] + 3.0, position[1] + 3.0) == pytest.approx(3.0)


def test_invalid_or_close_track_does_not_command_an_approach_or_retreat():
    start = (0.0, 0.0, 2.5)
    for target in ((3.25, 0.0, 1.0), (0.0, 0.0, 5.0), (float("nan"), 4.0, 0.0)):
        assert approach(start, target, 3.0, 1.0, 0.25) is None
