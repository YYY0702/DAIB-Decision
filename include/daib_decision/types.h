#pragma once

#include <cstdint>
#include <string>

namespace daib_decision
{

enum class Source : std::uint8_t
{
  UNKNOWN = 0,
  LIVO = 1,
  EXPLORER = 2,
  PLANNER = 3,
  PX4 = 4,
  PEER = 5,
  SUPERVISOR = 6
};

enum class HealthLevel : std::uint8_t
{
  UNKNOWN = 0,
  NOMINAL = 1,
  DEGRADED = 2,
  RESOURCE_LIMITED = 3,
  FAULT = 4
};

enum class MissionState : std::uint8_t
{
  BOOT = 0,
  PREFLIGHT = 1,
  TAKEOFF = 2,
  EXPLORE = 3,
  RETURN_HOME = 4,
  LAND = 5,
  COMPLETE = 6,
  EMERGENCY = 7
};

enum class ExecutionState : std::uint8_t
{
  WAIT_GOAL = 0,
  AUTHORIZE_GOAL = 1,
  EXECUTE = 2,
  REPLAN = 3,
  ESCAPE = 4,
  HOLD = 5,
  RECOVER = 6
};

enum class Action : std::uint8_t
{
  NONE = 0,
  ALLOW_GOAL = 1,
  RESELECT_GOAL = 2,
  ENTER_ESCAPE = 3,
  REDUCE_BUDGET = 4,
  HOLD = 5,
  RECOVER_MODULE = 6,
  RETURN_HOME = 7,
  LAND = 8,
  EMERGENCY = 9
};

enum class Profile : std::uint8_t
{
  NORMAL = 0,
  CONSERVATIVE = 1,
  OVERLOAD = 2
};

enum class AckState : std::uint8_t
{
  PENDING = 0,
  ACCEPTED = 1,
  EXECUTING = 2,
  SUCCEEDED = 3,
  REJECTED = 4,
  FAILED = 5,
  TIMED_OUT = 6
};

enum class EventType : std::uint16_t
{
  NONE = 0,
  MISSION_START = 1,
  TAKEOFF_CONFIRMED = 2,
  MISSION_COMPLETE = 3,
  HOME_REACHED = 4,
  LAND_CONFIRMED = 5,
  GOAL_AVAILABLE = 20,
  GOAL_REACHED = 21,
  GOAL_BLOCKED = 22,
  GOAL_STALLED = 23,
  NO_SAFE_FRONTIER = 24,
  ESCAPE_REQUIRED = 25,
  PLANNER_SUCCESS = 40,
  PLANNER_FAILURE = 41,
  TRAJECTORY_INVALID = 42,
  MODULE_RECOVERED = 60,
  MODULE_PROCESS_EXITED = 61,
  OPERATOR_HOLD = 80,
  OPERATOR_RETURN_HOME = 81,
  OPERATOR_LAND = 82,
  OPERATOR_EMERGENCY = 83
};

enum Fault : std::uint64_t
{
  FAULT_NONE = 0,
  GEOMETRY_DEGRADED = 1ULL << 0,
  CAMERA_LOST = 1ULL << 1,
  LIO_OVERLOAD = 1ULL << 2,
  ODOM_STALE = 1ULL << 3,
  PLANNING_CLOUD_STALE = 1ULL << 4,
  EXPLORER_STALE = 1ULL << 5,
  NO_SAFE_FRONTIER = 1ULL << 6,
  PLANNER_REPEATED_FAILURE = 1ULL << 7,
  TRAJECTORY_INVALID = 1ULL << 8,
  PX4_DISCONNECTED = 1ULL << 9,
  PX4_FAILSAFE = 1ULL << 10,
  PEER_LINK_INTERMITTENT = 1ULL << 11,
  PEER_LINK_LOST = 1ULL << 12,
  LOW_BATTERY = 1ULL << 13,
  MODULE_PROCESS_EXITED = 1ULL << 14,
  ACTION_ACK_TIMEOUT = 1ULL << 15,
  RECOVERY_EXHAUSTED = 1ULL << 16
};

struct ModuleStatus
{
  Source source = Source::UNKNOWN;
  std::uint64_t session = 0;
  std::uint64_t sequence = 0;
  double received_at_s = 0.0;
  double valid_for_s = 0.0;
  HealthLevel health = HealthLevel::UNKNOWN;
  std::uint64_t fault_mask = FAULT_NONE;
  bool ready = false;
  std::uint64_t generation = 0;
  bool trajectory_valid = false;
  std::uint32_t consecutive_failures = 0;
  double metric_primary = 0.0;
  double metric_secondary = 0.0;
};

struct Event
{
  Source source = Source::UNKNOWN;
  EventType type = EventType::NONE;
  std::uint64_t session = 0;
  std::uint64_t sequence = 0;
  double received_at_s = 0.0;
  double valid_for_s = 1.0;
  std::uint64_t generation = 0;
  Source affected = Source::UNKNOWN;
  std::uint64_t reason_mask = FAULT_NONE;
};

struct DecisionCommand
{
  std::uint64_t decision_session = 0;
  std::uint64_t mission_id = 0;
  std::uint64_t command_id = 0;
  Action action = Action::NONE;
  Source target = Source::UNKNOWN;
  Source affected = Source::UNKNOWN;
  Profile profile = Profile::NORMAL;
  std::uint64_t target_generation = 0;
  std::uint64_t reason_mask = FAULT_NONE;
  double issued_at_s = 0.0;
  double valid_until_s = 0.0;
  double ack_deadline_s = 0.0;
  bool requires_ack = false;
};

struct ActionAck
{
  std::uint64_t decision_session = 0;
  std::uint64_t command_id = 0;
  Source source = Source::UNKNOWN;
  AckState state = AckState::PENDING;
  double received_at_s = 0.0;
  std::uint64_t reason_mask = FAULT_NONE;
};

struct DecisionPolicy
{
  double livo_timeout_s = 1.0;
  double explorer_timeout_s = 2.5;
  double planner_timeout_s = 1.0;
  double px4_timeout_s = 1.0;
  double peer_timeout_s = 3.0;
  double command_validity_s = 2.0;
  double action_ack_timeout_s = 2.0;
  double recovery_ack_timeout_s = 45.0;
  double action_min_hold_s = 0.5;
  std::uint32_t planner_failure_limit = 3;
  std::uint32_t blocked_before_escape = 2;
  bool require_px4 = true;
  bool require_planner_during_explore = true;
};

struct DecisionState
{
  std::uint64_t decision_session = 0;
  std::uint64_t mission_id = 0;
  MissionState mission = MissionState::BOOT;
  ExecutionState execution = ExecutionState::WAIT_GOAL;
  HealthLevel health = HealthLevel::UNKNOWN;
  std::uint64_t fault_mask = FAULT_NONE;
  std::uint64_t authorized_generation = 0;
  std::uint64_t pending_command_id = 0;
};

const char *toString(Source value);
const char *toString(HealthLevel value);
const char *toString(MissionState value);
const char *toString(ExecutionState value);
const char *toString(Action value);
const char *toString(Profile value);

}  // namespace daib_decision
