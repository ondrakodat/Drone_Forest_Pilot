# Header stamp is the intended start in the ROS clock domain.
# Clearance covers straight segments joining consecutive positions.
std_msgs/Header header
uint64 trajectory_id
uint64 map_revision
builtin_interfaces/Time expires_at
forestpilot_interfaces/TrajectoryPoint[] points
