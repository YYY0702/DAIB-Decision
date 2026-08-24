std_msgs/Header header

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_LIVO=1
uint8 SOURCE_EXPLORER=2
uint8 SOURCE_PLANNER=3
uint8 SOURCE_PX4=4
uint8 SOURCE_PEER=5
uint8 SOURCE_SUPERVISOR=6

uint8 HEALTH_UNKNOWN=0
uint8 HEALTH_NOMINAL=1
uint8 HEALTH_DEGRADED=2
uint8 HEALTH_RESOURCE_LIMITED=3
uint8 HEALTH_FAULT=4

uint8 source
uint64 session
uint64 sequence
float32 valid_for_s
uint8 health
uint64 fault_mask
bool ready
uint64 generation
bool trajectory_valid
uint32 consecutive_failures
float64 metric_primary
float64 metric_secondary
