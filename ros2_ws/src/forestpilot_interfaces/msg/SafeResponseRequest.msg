uint8 NONE=0
uint8 HOLD=1
uint8 LAND=2

# Retransmissions use the same request ID and deadline.
std_msgs/Header header
uint64 request_id
uint8 response
builtin_interfaces/Time expires_at
string detail
