uint8 READY=1
uint8 BLOCKED=2
uint8 NOT_FOUND=3

std_msgs/Header header
uint32 request
uint32 waypoint
uint8 state
string reason
nav_msgs/Path path
float64 planning_time_ms
uint32 expanded_cells
float64 raw_length
float64 length
uint32 straight_moves
uint32 diagonal_moves
uint32 turns
uint32 smoothing_passes
