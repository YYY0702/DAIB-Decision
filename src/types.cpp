#include "daib_decision/types.h"

namespace daib_decision
{

#define DAIB_CASE(value) case value: return #value

const char *toString(Source value)
{
  switch (value)
  {
    DAIB_CASE(Source::UNKNOWN); DAIB_CASE(Source::LIVO);
    DAIB_CASE(Source::EXPLORER); DAIB_CASE(Source::PLANNER);
    DAIB_CASE(Source::PX4); DAIB_CASE(Source::PEER);
    DAIB_CASE(Source::SUPERVISOR);
  }
  return "Source::INVALID";
}

const char *toString(HealthLevel value)
{
  switch (value)
  {
    DAIB_CASE(HealthLevel::UNKNOWN); DAIB_CASE(HealthLevel::NOMINAL);
    DAIB_CASE(HealthLevel::DEGRADED);
    DAIB_CASE(HealthLevel::RESOURCE_LIMITED); DAIB_CASE(HealthLevel::FAULT);
  }
  return "HealthLevel::INVALID";
}

const char *toString(MissionState value)
{
  switch (value)
  {
    DAIB_CASE(MissionState::BOOT); DAIB_CASE(MissionState::PREFLIGHT);
    DAIB_CASE(MissionState::TAKEOFF); DAIB_CASE(MissionState::EXPLORE);
    DAIB_CASE(MissionState::RETURN_HOME); DAIB_CASE(MissionState::LAND);
    DAIB_CASE(MissionState::COMPLETE); DAIB_CASE(MissionState::EMERGENCY);
  }
  return "MissionState::INVALID";
}

const char *toString(ExecutionState value)
{
  switch (value)
  {
    DAIB_CASE(ExecutionState::WAIT_GOAL);
    DAIB_CASE(ExecutionState::AUTHORIZE_GOAL);
    DAIB_CASE(ExecutionState::EXECUTE); DAIB_CASE(ExecutionState::REPLAN);
    DAIB_CASE(ExecutionState::ESCAPE); DAIB_CASE(ExecutionState::HOLD);
    DAIB_CASE(ExecutionState::RECOVER);
  }
  return "ExecutionState::INVALID";
}

const char *toString(Action value)
{
  switch (value)
  {
    DAIB_CASE(Action::NONE); DAIB_CASE(Action::ALLOW_GOAL);
    DAIB_CASE(Action::RESELECT_GOAL); DAIB_CASE(Action::ENTER_ESCAPE);
    DAIB_CASE(Action::REDUCE_BUDGET); DAIB_CASE(Action::HOLD);
    DAIB_CASE(Action::RECOVER_MODULE); DAIB_CASE(Action::RETURN_HOME);
    DAIB_CASE(Action::LAND); DAIB_CASE(Action::EMERGENCY);
  }
  return "Action::INVALID";
}

const char *toString(Profile value)
{
  switch (value)
  {
    DAIB_CASE(Profile::NORMAL); DAIB_CASE(Profile::CONSERVATIVE);
    DAIB_CASE(Profile::OVERLOAD);
  }
  return "Profile::INVALID";
}

#undef DAIB_CASE

}  // namespace daib_decision
