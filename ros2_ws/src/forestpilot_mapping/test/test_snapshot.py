import numpy as np
import pytest
from geometry_msgs.msg import Point
from rclpy.serialization import serialize_message

from forestpilot_interfaces.msg import OccupancyGrid3D, OccupancyVoxel
from forestpilot_mapping.snapshot import CellState, OccupancySnapshot, occupancy_message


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


@pytest.fixture(params=("typed", "serialized"))
def make_snapshot(request):
    def create(message):
        data = serialize_message(message) if request.param == "serialized" else message
        return OccupancySnapshot(occupancy_message(data))

    return create


def test_free_occupied_unknown_and_out_of_bounds_are_distinct(make_snapshot):
    snapshot = make_snapshot(grid())
    assert snapshot.point_state(Point(x=-1.0)) == CellState.FREE
    assert snapshot.point_state(Point(x=-0.5)) == CellState.OCCUPIED
    assert snapshot.point_state(Point(x=0.0)) == CellState.UNKNOWN
    assert snapshot.point_state(Point(x=1.0)) == CellState.OUT_OF_BOUNDS
    assert snapshot.point_state(Point(x=float("nan"))) == CellState.OUT_OF_BOUNDS


def test_reject_duplicate_and_unobserved_voxel_entries(make_snapshot):
    msg = grid()
    msg.voxels.append(msg.voxels[0])
    with pytest.raises(ValueError, match="duplicate"):
        make_snapshot(msg)
    msg.voxels.pop()
    msg.voxels[0].state = 0
    with pytest.raises(ValueError, match="invalid state"):
        make_snapshot(msg)
    msg.voxels[0].state = OccupancyVoxel.FREE
    msg.voxels[0].index = [4, 0, 0]
    with pytest.raises(ValueError, match="out-of-bounds"):
        make_snapshot(msg)


def test_snapshot_normalizes_ros_uint32_keys_and_accepts_integral_queries(make_snapshot):
    snapshot = make_snapshot(grid())
    assert all(type(count) is int for count in snapshot.size)
    occupied = next(snapshot.indices(CellState.OCCUPIED))
    assert all(type(axis) is int for axis in occupied)
    assert snapshot.cell_state(np.array(occupied, dtype=np.uint32)) == CellState.OCCUPIED
    assert snapshot.cell_state((1.0, 0.0, 0.0)) == CellState.OUT_OF_BOUNDS
    assert snapshot.cell_state((-1, 0, 0)) == CellState.OUT_OF_BOUNDS
    assert snapshot.cell_state((1, 0)) == CellState.OUT_OF_BOUNDS


def test_clock_zero_can_invalidate_an_existing_snapshot_with_an_empty_grid(make_snapshot):
    msg = grid()
    msg.header.stamp.sec = 0
    with pytest.raises(ValueError, match="valid stamp"):
        make_snapshot(msg)
    msg.voxels.clear()
    assert make_snapshot(msg).cell_state((0, 0, 0)) == CellState.UNKNOWN
    msg.header.stamp.nanosec = 1_000_000_000
    with pytest.raises(ValueError, match="valid stamp"):
        make_snapshot(msg)


def test_truncated_occupancy_data_is_rejected():
    with pytest.raises(ValueError, match="invalid serialized occupancy"):
        occupancy_message(serialize_message(grid())[:-12])
