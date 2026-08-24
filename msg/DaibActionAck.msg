std_msgs/Header header

uint8 ACK_PENDING=0
uint8 ACK_ACCEPTED=1
uint8 ACK_EXECUTING=2
uint8 ACK_SUCCEEDED=3
uint8 ACK_REJECTED=4
uint8 ACK_FAILED=5
uint8 ACK_TIMED_OUT=6

uint64 decision_session
uint64 command_id
uint8 source
uint8 ack_state
uint64 reason_mask
