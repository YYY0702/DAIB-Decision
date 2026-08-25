#include "daib_decision/decision_hfsm.h"

namespace daib_decision
{

void DecisionHfsm::setIdentity(std::uint64_t decision_session,
                               std::uint64_t mission_id)
{
  state_.decision_session = decision_session;
  state_.mission_id = mission_id;
}

void DecisionHfsm::updateHealth(HealthLevel health, std::uint64_t fault_mask)
{
  state_.health = health;
  state_.fault_mask = fault_mask;
}

void DecisionHfsm::onEvent(EventType event)
{
  switch (event)
  {
    case EventType::MISSION_START:
      if (state_.mission == MissionState::BOOT)
        state_.mission = MissionState::PREFLIGHT;
      break;
    case EventType::TAKEOFF_CONFIRMED:
      if (state_.mission == MissionState::PREFLIGHT ||
          state_.mission == MissionState::TAKEOFF)
        state_.mission = MissionState::EXPLORE;
      break;
    case EventType::MISSION_COMPLETE:
      if (state_.mission == MissionState::EXPLORE)
        state_.mission = MissionState::RETURN_HOME;
      break;
    case EventType::HOME_REACHED:
      if (state_.mission == MissionState::RETURN_HOME)
        state_.mission = MissionState::LAND;
      break;
    case EventType::LAND_CONFIRMED:
      if (state_.mission == MissionState::LAND)
        state_.mission = MissionState::COMPLETE;
      break;
    case EventType::PLANNER_SUCCESS:
      if (state_.execution == ExecutionState::AUTHORIZE_GOAL ||
          state_.execution == ExecutionState::REPLAN)
        state_.execution = ExecutionState::EXECUTE;
      break;
    case EventType::GOAL_REACHED:
      state_.execution = ExecutionState::WAIT_GOAL;
      break;
    default:
      break;
  }
}

void DecisionHfsm::onCommand(const DecisionCommand &command)
{
  state_.pending_command_id = command.requires_ack ? command.command_id : 0;
  switch (command.action)
  {
    case Action::ALLOW_GOAL:
      state_.execution = ExecutionState::AUTHORIZE_GOAL;
      break;
    case Action::RESELECT_GOAL:
      state_.execution = ExecutionState::WAIT_GOAL;
      break;
    case Action::ENTER_ESCAPE:
      state_.execution = ExecutionState::ESCAPE;
      break;
    case Action::HOLD:
      state_.execution = ExecutionState::HOLD;
      break;
    case Action::RECOVER_MODULE:
      state_.execution = ExecutionState::RECOVER;
      break;
    case Action::RETURN_HOME:
      state_.mission = MissionState::RETURN_HOME;
      break;
    case Action::LAND:
      state_.mission = MissionState::LAND;
      break;
    case Action::EMERGENCY:
      state_.mission = MissionState::EMERGENCY;
      state_.execution = ExecutionState::HOLD;
      break;
    default:
      break;
  }
}

void DecisionHfsm::onAck(const DecisionCommand &command, const ActionAck &ack)
{
  if (ack.command_id != state_.pending_command_id) return;
  if (ack.state == AckState::SUCCEEDED)
  {
    if (command.action == Action::ALLOW_GOAL)
    {
      state_.authorized_generation = command.target_generation;
      state_.execution = ExecutionState::EXECUTE;
    }
    else if (command.action == Action::RECOVER_MODULE)
    {
      if (command.affected == Source::EXPLORER)
        state_.authorized_generation = 0;
      state_.execution = ExecutionState::WAIT_GOAL;
    }
  }
  if (ack.state == AckState::SUCCEEDED || ack.state == AckState::REJECTED ||
      ack.state == AckState::FAILED || ack.state == AckState::TIMED_OUT)
    state_.pending_command_id = 0;
}

}  // namespace daib_decision
