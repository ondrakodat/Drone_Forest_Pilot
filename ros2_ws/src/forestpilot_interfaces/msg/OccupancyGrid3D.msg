# Axis-aligned grid. Origin is the lower XYZ corner in header.frame_id.
# A cleared map at the start of a clock epoch may have a zero stamp and no voxels.
std_msgs/Header header
# Opaque identity for the published geometry and observations.
uint64 revision
float64 resolution
geometry_msgs/Point origin
uint32[3] size
# Missing in-bounds indices are unknown. Entries must be unique.
forestpilot_interfaces/OccupancyVoxel[] voxels
