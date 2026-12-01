import pytest
from geometry_msgs.msg import Point

from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_mapping.snapshot import CellState, OccupancySnapshot


def grid():
    msg = OccupancyGrid3D(resolution=0.5, size=[4, 4, 4], revision=1)
    msg.header.frame_id = "map"
    msg.header.stamp.sec = 1
    msg.origin.x = -1.0
    msg.voxels = [
        OccupancyVoxel(index=[0, 0, 0], state=OccupancyVoxel.FREE),
        OccupancyVoxel(index=[1, 0, 0], state=OccupancyVoxel.OCCUPIED),
    ]
    return msg


def test_free_occupied_unknown_and_out_of_bounds_are_distinct():
    snapshot = OccupancySnapshot(grid())
    assert snapshot.point_state(Point(x=-1.0)) == CellState.FREE
    assert snapshot.point_state(Point(x=-0.5)) == CellState.OCCUPIED
    assert snapshot.point_state(Point(x=0.0)) == CellState.UNKNOWN
    assert snapshot.point_state(Point(x=1.0)) == CellState.OUT_OF_BOUNDS
    assert snapshot.point_state(Point(x=float("nan"))) == CellState.OUT_OF_BOUNDS


def test_reject_duplicate_and_unobserved_voxel_entries():
    msg = grid()
    msg.voxels.append(msg.voxels[0])
    with pytest.raises(ValueError, match="duplicate"):
        OccupancySnapshot(msg)
    msg.voxels.pop()
    msg.voxels[0].state = 0
    with pytest.raises(ValueError, match="invalid state"):
        OccupancySnapshot(msg)


def test_clock_zero_can_invalidate_an_existing_snapshot_with_an_empty_grid():
    msg = grid()
    msg.header.stamp.sec = 0
    with pytest.raises(ValueError, match="valid stamp"):
        OccupancySnapshot(msg)
    msg.voxels.clear()
    assert OccupancySnapshot(msg).cell_state((0, 0, 0)) == CellState.UNKNOWN
    msg.header.stamp.nanosec = 1_000_000_000
    with pytest.raises(ValueError, match="valid stamp"):
        OccupancySnapshot(msg)
