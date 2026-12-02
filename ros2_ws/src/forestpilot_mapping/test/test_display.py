from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from forestpilot_interfaces.msg import OccupancyGrid3D
from forestpilot_mapping.grid import SparseOccupancyGrid
from forestpilot_mapping.snapshot import CellState, GridGeometry
from forestpilot_mapping_transport import MapProducts


def test_products_follow_state_changes_and_clear_after_reset():
    mapping = SparseOccupancyGrid(GridGeometry((1.0, -2.0, 0.0), (3, 2, 2), 0.5))
    geometry = mapping.geometry
    products = MapProducts(geometry.origin, geometry.size, geometry.resolution, 0)

    def publish(header, revision):
        products.prepare(mapping.cells, header.frame_id, header.stamp.sec, header.stamp.nanosec, revision)
        return (deserialize_message(products.snapshot(), OccupancyGrid3D),
                deserialize_message(products.markers(), MarkerArray),
                deserialize_message(products.slice(), OccupancyGrid))

    free = (2, 0, 0)
    hit = (0, 1, 0)
    mapping.cells.update({free: CellState.FREE, hit: CellState.OCCUPIED, (0, 0, 1): CellState.OCCUPIED})
    header = Header(frame_id="odom")
    header.stamp.sec = 1
    first, markers, slice_grid = publish(header, 1)
    free_marker, occupied_marker, bounds = markers.markers
    assert [tuple(voxel.index) for voxel in first.voxels] == [(0, 0, 1), hit, free]
    assert [(p.x, p.y, p.z) for p in free_marker.points] == [mapping.geometry.center(free)]
    assert [(p.x, p.y, p.z) for p in occupied_marker.points] == [
        mapping.geometry.center(hit), mapping.geometry.center((0, 0, 1)),
    ]
    assert len(bounds.points) == 24
    assert list(slice_grid.data) == [-1, -1, 0, 100, -1, -1]

    later = Header(frame_id="odom")
    later.stamp.sec = 2
    occupancy, markers, slice_grid = publish(later, 2)
    assert occupancy.header == later and occupancy.revision == 2
    assert all(marker.header == later for marker in markers.markers)
    assert slice_grid.header == later

    mapping.cells[free] = CellState.OCCUPIED
    occupancy, markers, slice_grid = publish(later, 3)
    assert occupancy.voxels[-1].state == CellState.OCCUPIED
    assert first.voxels[-1].state == CellState.FREE
    assert markers.markers[0].action == Marker.DELETE
    assert list(slice_grid.data) == [-1, -1, 100, 100, -1, -1]

    mapping.cells.clear()
    reset = Header(frame_id="odom")
    occupancy, markers, slice_grid = publish(reset, 4)
    assert not occupancy.voxels
    assert [marker.action for marker in markers.markers] == [Marker.DELETE, Marker.DELETE, Marker.ADD]
    assert list(slice_grid.data) == [-1] * 6
