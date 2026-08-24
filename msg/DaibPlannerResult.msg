std_msgs/Header header

uint8 RESULT_UNKNOWN=0
uint8 RESULT_ACCEPTED=1
uint8 RESULT_SUCCESS=2
uint8 RESULT_FAILED=3
uint8 RESULT_EMERGENCY_STOP=4

uint64 session
uint64 sequence
uint64 requested_generation
uint64 active_generation
uint8 result
uint64 failure_reason
uint32 consecutive_failures
bool trajectory_valid
time trajectory_valid_until
time planning_start_stamp
time trajectory_ready_stamp
