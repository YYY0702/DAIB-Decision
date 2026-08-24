#include "daib_decision/action_tracker.h"

namespace daib_decision
{

void ActionTracker::start(const DecisionCommand &command)
{
  command_ = command;
  pending_ = command.requires_ack;
}

bool ActionTracker::acknowledge(const ActionAck &ack)
{
  if (!pending_ || ack.decision_session != command_.decision_session ||
      ack.command_id != command_.command_id ||
      (command_.target != Source::UNKNOWN && ack.source != command_.target))
    return false;
  if (ack.state == AckState::SUCCEEDED || ack.state == AckState::REJECTED ||
      ack.state == AckState::FAILED || ack.state == AckState::TIMED_OUT)
    pending_ = false;
  return true;
}

bool ActionTracker::timedOut(double now_s) const
{
  return pending_ && command_.ack_deadline_s > 0.0 &&
         now_s >= command_.ack_deadline_s;
}

bool ActionTracker::canPreempt(Action action) const
{
  return !pending_ || priority(action) > priority(command_.action);
}

void ActionTracker::clear()
{
  pending_ = false;
  command_ = DecisionCommand{};
}

int ActionTracker::priority(Action action)
{
  switch (action)
  {
    case Action::EMERGENCY: return 100;
    case Action::LAND: return 90;
    case Action::RETURN_HOME: return 80;
    case Action::HOLD: return 70;
    case Action::RECOVER_MODULE: return 60;
    case Action::ENTER_ESCAPE: return 50;
    case Action::RESELECT_GOAL: return 40;
    case Action::REDUCE_BUDGET: return 30;
    case Action::ALLOW_GOAL: return 20;
    case Action::NONE: return 0;
  }
  return 0;
}

}  // namespace daib_decision
