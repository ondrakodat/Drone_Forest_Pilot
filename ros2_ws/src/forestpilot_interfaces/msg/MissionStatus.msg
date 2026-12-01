uint8 IDLE=0
uint8 INITIALIZING=1
uint8 EXPLORING=2
uint8 TARGET_SELECTED=3
uint8 NAVIGATING=4
uint8 REPLANNING=5
uint8 PAUSED=6
uint8 COMPLETED=7
uint8 FAILED=8
uint8 ABORTED=9

std_msgs/Header header
uint8 state
uint64 target_id
string detail
