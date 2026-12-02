# A consumer must match both IDs and enforce expiry and its own receipt watchdog.
std_msgs/Header header
uint64 trajectory_id
uint64 map_revision
bool granted
builtin_interfaces/Time expires_at
string detail
