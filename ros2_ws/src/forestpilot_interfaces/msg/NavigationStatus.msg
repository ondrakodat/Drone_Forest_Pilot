uint8 INACTIVE=0
uint8 PLANNING=1
uint8 CANDIDATE_READY=2
uint8 REJECTED=3
uint8 EXECUTING=4

std_msgs/Header header
uint8 state
uint64 trajectory_id
uint64 map_revision
string detail
