import numpy as np
import pytest
from std_msgs.msg import Header

from forestpilot_mapping._voxel_rays import integrate as integrate_voxel_rays, ray_is_free
from forestpilot_mapping.grid import SparseOccupancyGrid, ray_cells
from forestpilot_mapping.snapshot import CellState, GridGeometry, OccupancySnapshot


def grid():
    return SparseOccupancyGrid(GridGeometry((0.0, 0.0, 0.0), (6, 6, 6), 1.0))


def test_ray_marks_free_before_hit_and_leaves_voxels_behind_it_unknown():
    mapping = grid()
    assert mapping.integrate((0.5, 0.5, 0.5), np.array([[3.5, 0.5, 0.5]]), 10)
    assert mapping.cells == {
        (0, 0, 0): CellState.FREE, (1, 0, 0): CellState.FREE,
        (2, 0, 0): CellState.FREE, (3, 0, 0): CellState.OCCUPIED,
    }
    header = Header(frame_id="odom")
    header.stamp.sec = 1
    snapshot = OccupancySnapshot(mapping.snapshot(header, 1))
    assert snapshot.cell_state((4, 0, 0)) == CellState.UNKNOWN
    assert snapshot.cell_state((6, 0, 0)) == CellState.OUT_OF_BOUNDS


def test_hits_from_current_and_previous_scans_block_free_evidence():
    mapping = grid()
    origin = (0.5, 0.5, 0.5)
    assert mapping.integrate(origin, np.array([[5.5, 0.5, 0.5], [2.5, 0.5, 0.5]]), 1)
    assert mapping.cells[(2, 0, 0)] == mapping.cells[(5, 0, 0)] == CellState.OCCUPIED
    assert (3, 0, 0) not in mapping.cells
    assert mapping.integrate(origin, np.array([[9.0, 0.5, 0.5]]), 1)
    assert mapping.cells[(2, 0, 0)] == CellState.OCCUPIED
    assert (3, 0, 0) not in mapping.cells


@pytest.mark.parametrize("reverse", [False, True])
def test_fused_clouds_record_other_sensor_hits_before_clearing_rays(reverse):
    mapping = grid()
    observations = [
        mapping.prepare_observation((0.5, 0.5, 0.5), np.array([[5.5, 0.5, 0.5]]), 1),
        mapping.prepare_observation((3.5, 1.5, 0.5), np.array([[2.5, 0.5, 0.5]]), 1),
    ]
    if reverse:
        observations.reverse()
    mapping.integrate_observations(observations)
    assert mapping.cells == {
        (0, 0, 0): CellState.FREE, (1, 0, 0): CellState.FREE, (3, 1, 0): CellState.FREE,
        (2, 0, 0): CellState.OCCUPIED, (5, 0, 0): CellState.OCCUPIED,
    }


def test_rays_to_out_of_bounds_hits_clip_and_invalid_measurements_do_not_clear():
    mapping = grid()
    origin = (0.5, 0.5, 0.5)
    assert mapping.integrate(origin, np.array([[0.5, 0.5, 20.0]]), 1)
    assert mapping.cells == {(0, 0, z): CellState.FREE for z in range(6)}
    before = mapping.cells.copy()
    assert not mapping.integrate(origin, np.array([[np.nan, 4.0, 4.0], [np.inf, 0, 0], origin]), 10)
    assert not mapping.integrate((-1.0, 0.5, 0.5), np.array([[3.5, 0.5, 0.5]]), 1)
    assert mapping.cells == before


def test_diagonal_and_boundary_rays_skip_cells_touched_only_at_a_corner_or_face():
    assert list(ray_cells((0.5, 0.5, 0.5), (3.5, 3.5, 3.5), (6, 6, 6))) == [(i, i, i) for i in range(4)]
    assert list(ray_cells((3.0, 0.5, 0.5), (1.0, 0.5, 0.5), (6, 6, 6))) == [(2, 0, 0), (1, 0, 0)]
    assert list(ray_cells((0.0, 0.5, 0.5), (-1.0, 0.5, 0.5), (6, 6, 6))) == []


def test_native_visibility_matches_python_crossings_with_each_possible_blocker():
    rng = np.random.default_rng(42)
    endpoints = [(3., 3., 3.), (3., 3., 3. + 1e-13), (1., 0.5, 0.5)]
    endpoints.extend(map(tuple, rng.integers(0, 12, size=(100, 3)) / 2))
    size = (6, 6, 6)
    for start in ((0., 0.5, 0.5), (3., 0.5, 0.5), (0.5, 0.5, 0.5)):
        for end in [start, *endpoints]:
            free = frozenset(ray_cells(start, end, size))
            assert ray_is_free(start, end, size, free)
            for blocked in free:
                assert not ray_is_free(start, end, size, free - {blocked})
    assert not ray_is_free((0.5, 0.5, 0.5), (6., 0.5, 0.5), size, set())


def test_native_batch_matches_reference_at_faces_corners_and_occlusions():
    rng = np.random.default_rng(42)
    ends = np.vstack((
        [[3, 3, 3], [3, 3, 3 + 1e-13], [-2, 0.5, 0.5], [6.5, 6.5, 6.5], [3, 0.5, 0.5]],
        rng.integers(-4, 17, size=(100, 3)) / 2,
    ))
    hit_points = np.array([[5.1, 0.1, 0.9], [5.9, 0.9, 0.1], [6.0, 0.1, 0.1], [-0.1, 0.1, 0.1]])
    size = (np.int64(6), 6, 6)
    for start in ((0.0, 0.5, 0.5), (3.0, 0.5, 0.5), (0.5, 0.5, 0.5)):
        cells = {(2, 0, 0): CellState.OCCUPIED, (3, 3, 3): int(CellState.OCCUPIED),
                 (5, 0, 0): CellState.FREE}
        expected = cells.copy()
        expected[(5, 0, 0)] = CellState.OCCUPIED
        for endpoint in ends.tolist():
            for cell in ray_cells(start, endpoint, size):
                if expected.get(cell) == CellState.OCCUPIED:
                    break
                expected.setdefault(cell, CellState.FREE)

        integrate_voxel_rays(start, hit_points, ends, size, cells, CellState.FREE, CellState.OCCUPIED)
        assert cells == expected


def test_native_batch_checks_buffer_before_changing_occupancy():
    cells = {}
    with pytest.raises(ValueError, match="native float64"):
        integrate_voxel_rays((0.5, 0.5, 0.5), np.ones((1, 3)), np.ones((1, 3), dtype=np.float32),
                             (6, 6, 6), cells, CellState.FREE, CellState.OCCUPIED)
    assert not cells
