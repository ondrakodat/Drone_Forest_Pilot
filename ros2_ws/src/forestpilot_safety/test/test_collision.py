from itertools import product

import pytest
from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_interfaces.srv import CheckClearance
from forestpilot_mapping.snapshot import OccupancySnapshot

from forestpilot_safety.collision import swept_clearance, vehicle_padding

RESULT = CheckClearance.Response


def known_grid(blocked=None, unknown=None):
    message = OccupancyGrid3D(resolution=1.0, size=(8, 8, 8), revision=1)
    message.header.frame_id = "odom"
    message.header.stamp.sec = 1
    message.voxels = [
        OccupancyVoxel(index=index, state=OccupancyVoxel.OCCUPIED if index == blocked else OccupancyVoxel.FREE)
        for index in product(range(8), repeat=3) if index != unknown
    ]
    return OccupancySnapshot(message)


def test_point_and_stationary_envelope_distinguish_free_occupied_and_unknown():
    snapshot = known_grid(blocked=(3, 3, 3), unknown=(4, 3, 3))
    assert swept_clearance(snapshot, [(2.5, 3.5, 3.5)], 0, 100).code == RESULT.CLEAR
    assert swept_clearance(snapshot, [(3.5, 3.5, 3.5)], 0, 100).code == RESULT.OCCUPIED
    assert swept_clearance(snapshot, [(4.5, 3.5, 3.5)], 0, 100).code == RESULT.UNKNOWN
    assert swept_clearance(snapshot, [(2.5, 3.5, 3.5)], 0.5, 100).code == RESULT.OCCUPIED


def test_clear_endpoints_do_not_hide_an_obstacle_between_the_samples():
    snapshot = known_grid(blocked=(3, 3, 3), unknown=(2, 3, 3))
    result = swept_clearance(snapshot, [(1.5, 3.5, 3.5), (5.5, 3.5, 3.5)], 0.1, 100)
    assert result.code == RESULT.OCCUPIED
    assert "segment 0" in result.detail and "(3, 3, 3)" in result.detail


def test_diagonal_sweep_checks_real_intersections_including_tangency():
    trajectory = [(1.5, 1.5, 3.5), (5.5, 5.5, 3.5)]
    assert swept_clearance(known_grid(blocked=(1, 5, 3)), trajectory, 0.3, 500).code == RESULT.CLEAR
    assert swept_clearance(known_grid(blocked=(3, 2, 3)), trajectory, 0, 500).code == RESULT.OCCUPIED


def test_repeated_bounds_preserve_the_budget_and_check_nonfree_voxels_on_each_segment():
    trajectory = [(1.75, 1.25, 3.5), (3.2, 3.1, 3.5), (1.15, 1.88, 3.5)]
    free = known_grid()
    result = swept_clearance(free, trajectory, 0, 18)
    assert result.code == RESULT.CLEAR and result.checked_cells == 18
    limited = swept_clearance(free, trajectory, 0, 17)
    assert limited.code == RESULT.INVALID_CANDIDATE and limited.checked_cells == 9

    occupied = known_grid(blocked=(1, 2, 3))
    result = swept_clearance(occupied, trajectory, 0, 18)
    assert result.code == RESULT.OCCUPIED and "segment 1" in result.detail


def test_volume_and_uncertainty_can_block_a_clear_centerline():
    snapshot = known_grid(blocked=(3, 3, 4))
    trajectory = [(1.5, 3.5, 3.5), (5.5, 3.5, 3.5)]
    assert swept_clearance(snapshot, trajectory, 0.49, 100).code == RESULT.CLEAR
    assert swept_clearance(snapshot, trajectory, 0.5, 100).code == RESULT.OCCUPIED
    expected = vehicle_padding((0.6, 0.6, 0.6), 0.1, 0.05)
    assert expected == pytest.approx(3 ** 0.5 * 0.3 + 0.15)
    with pytest.raises(ValueError):
        vehicle_padding((0.6, 0.6, 0.6), 0.1, -0.05)


def test_unknown_boundary_and_excessive_work_fail_closed():
    snapshot = known_grid(unknown=(3, 3, 3))
    centerline = [(1.1, 3.5, 3.5), (5.5, 3.5, 3.5)]
    assert swept_clearance(snapshot, centerline, 0.2, 100).code == RESULT.UNKNOWN
    assert swept_clearance(snapshot, [(0.5, 3.5, 3.5)], 0.5, 100).code == RESULT.OUT_OF_BOUNDS
    assert swept_clearance(snapshot, [(7.5, 3.5, 3.5)], 0.5, 100).code == RESULT.OUT_OF_BOUNDS
    assert swept_clearance(snapshot, centerline, 0.2, 2).code == RESULT.INVALID_CANDIDATE
    assert swept_clearance(snapshot, centerline, -0.2, 100).code == RESULT.INVALID_CANDIDATE
