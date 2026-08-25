std_msgs/Header header

uint8 ACTION_NONE=0
uint8 ACTION_ALLOW_GOAL=1
uint8 ACTION_RESELECT_GOAL=2
uint8 ACTION_ENTER_ESCAPE=3
uint8 ACTION_REDUCE_BUDGET=4
uint8 ACTION_HOLD=5
uint8 ACTION_RECOVER_MODULE=6
uint8 ACTION_RETURN_HOME=7
uint8 ACTION_LAND=8
uint8 ACTION_EMERGENCY=9

uint8 PROFILE_NORMAL=0
uint8 PROFILE_CONSERVATIVE=1
uint8 PROFILE_OVERLOAD=2

uint64 decision_session
uint64 mission_id
uint64 command_id
uint8 action
uint8 target_source
uint8 affected_source
uint8 profile
uint64 target_generation
uint64 reason_mask
time valid_until
time ack_deadline
bool requires_ack
