import numpy as np
from std_msgs.msg import Header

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
