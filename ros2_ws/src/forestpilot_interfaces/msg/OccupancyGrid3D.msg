# Axis-aligned grid. Origin is the lower XYZ corner in header.frame_id.
std_msgs/Header header
uint64 revision
float64 resolution
geometry_msgs/Point origin
uint32[3] size
# Missing in-bounds indices are unknown. Entries must be unique.
forestpilot_interfaces/OccupancyVoxel[] voxels
