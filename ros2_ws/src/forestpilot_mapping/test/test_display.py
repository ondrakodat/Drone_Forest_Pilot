from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from forestpilot_mapping.display import MapProducts
from forestpilot_mapping.grid import SparseOccupancyGrid
from forestpilot_mapping.snapshot import CellState, GridGeometry


def test_products_follow_state_changes_and_clear_after_reset():
    mapping = SparseOccupancyGrid(GridGeometry((1.0, -2.0, 0.0), (3, 2, 2), 0.5))
    products = MapProducts(mapping, level=0)
    free = (2, 0, 0)
    hit = (0, 1, 0)
    mapping.cells.update({free: CellState.FREE, hit: CellState.OCCUPIED, (0, 0, 1): CellState.OCCUPIED})
    header = Header(frame_id="odom")
    header.stamp.sec = 1
    products.prepare()
    first = products.snapshot(header, 1)
    free_marker, occupied_marker, bounds = products.markers(header).markers
    assert [tuple(voxel.index) for voxel in first.voxels] == [(0, 0, 1), hit, free]
    assert [(p.x, p.y, p.z) for p in free_marker.points] == [mapping.geometry.center(free)]
    assert [(p.x, p.y, p.z) for p in occupied_marker.points] == [
        mapping.geometry.center(hit), mapping.geometry.center((0, 0, 1)),
    ]
    assert len(bounds.points) == 24
    assert list(products.slice(header).data) == [-1, -1, 0, 100, -1, -1]

    later = Header(frame_id="odom")
    later.stamp.sec = 2
    products.prepare()
    assert products.snapshot(later, 2).header == later
    assert all(marker.header == later for marker in products.markers(later).markers)
    assert products.slice(later).header == later

    mapping.cells[free] = CellState.OCCUPIED
    products.prepare()
    assert products.snapshot(later, 3).voxels[-1].state == CellState.OCCUPIED
    assert first.voxels[-1].state == CellState.FREE
    assert products.markers(later).markers[0].action == Marker.DELETE
    assert list(products.slice(later).data) == [-1, -1, 100, 100, -1, -1]

    mapping.cells.clear()
    reset = Header(frame_id="odom")
    products.prepare()
    assert not products.snapshot(reset, 4).voxels
    assert [marker.action for marker in products.markers(reset).markers] == [Marker.DELETE, Marker.DELETE, Marker.ADD]
    assert list(products.slice(reset).data) == [-1] * 6
