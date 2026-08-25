#include "daib_decision/decision_core.h"

#include <algorithm>

namespace daib_decision
{

DecisionCore::DecisionCore(const DecisionPolicy &policy,
                           std::uint64_t decision_session,
                           std::uint64_t mission_id)
    : policy_(policy),
      decision_session_(decision_session),
      mission_id_(mission_id)
{
  hfsm_.setIdentity(decision_session_, mission_id_);
}

IngestResult DecisionCore::ingestStatus(const ModuleStatus &status)
{
  const IngestResult result = snapshot_.ingest(status);
  const auto lockout = recovery_lockout_session_.find(status.source);
  if (result == IngestResult::ACCEPTED &&
      lockout != recovery_lockout_session_.end() &&
      status.session > lockout->second && status.ready &&
      status.health != HealthLevel::FAULT)
    recovery_lockout_session_.erase(lockout);
  return result;
}

IngestResult DecisionCore::ingestEvent(const Event &event)
{
  const IngestResult result = arbiter_.ingest(event);
  if (result == IngestResult::ACCEPTED) hfsm_.onEvent(event.type);
  return result;
}

bool DecisionCore::ingestAck(const ActionAck &ack)
{
  if (!action_tracker_.hasPending()) return false;
  const DecisionCommand command = action_tracker_.pending();
  if (!action_tracker_.acknowledge(ack)) return false;
  if (command.action == Action::RECOVER_MODULE &&
      (ack.state == AckState::FAILED || ack.state == AckState::REJECTED ||
       ack.state == AckState::TIMED_OUT))
  {
    ModuleStatus status;
    const std::uint64_t failed_session =
        snapshot_.get(command.affected, status) ? status.session : 0;
    recovery_lockout_session_[command.affected] = failed_session;
  }
  if (command.action == Action::RECOVER_MODULE &&
      ack.state == AckState::SUCCEEDED &&
      command.affected == Source::PLANNER)
    reselect_after_planner_recovery_ = true;
  hfsm_.onAck(command, ack);
  return true;
}

void DecisionCore::updateHealth(double now_s)
{
  HealthLevel level = HealthLevel::NOMINAL;
  std::uint64_t faults = FAULT_NONE;
  const Source sources[] = {Source::LIVO, Source::EXPLORER, Source::PLANNER,
                            Source::PX4, Source::PEER};
  for (Source source : sources)
  {
    ModuleStatus status;
    if (!snapshot_.get(source, status)) continue;
    faults |= status.fault_mask;
    HealthLevel source_level = status.health;
    if (source == Source::PEER && source_level == HealthLevel::FAULT)
      source_level = HealthLevel::DEGRADED;
    if (static_cast<int>(source_level) > static_cast<int>(level))
      level = source_level;
  }
  if (!snapshot_.fresh(Source::LIVO, now_s, policy_.livo_timeout_s))
  {
    faults |= ODOM_STALE;
    level = HealthLevel::FAULT;
  }
  if (policy_.require_px4 &&
      !snapshot_.fresh(Source::PX4, now_s, policy_.px4_timeout_s))
  {
    faults |= PX4_DISCONNECTED;
    level = HealthLevel::FAULT;
  }
  if (hfsm_.state().mission == MissionState::EXPLORE &&
      !snapshot_.fresh(Source::EXPLORER, now_s,
                       policy_.explorer_timeout_s))
  {
    faults |= EXPLORER_STALE;
    level = HealthLevel::FAULT;
  }
  if (hfsm_.state().mission == MissionState::EXPLORE &&
      policy_.require_planner_during_explore &&
      !snapshot_.fresh(Source::PLANNER, now_s, policy_.planner_timeout_s))
  {
    faults |= PLANNING_CLOUD_STALE;
    level = HealthLevel::FAULT;
  }
  hfsm_.updateHealth(level, faults);
}

bool DecisionCore::sameAsLast(const ActionCandidate &candidate,
                              double now_s) const
{
  (void)now_s;
  if (candidate.action != last_action_ || candidate.profile != last_profile_ ||
      candidate.generation != last_generation_ ||
      candidate.affected != last_affected_ ||
      candidate.reason_mask != last_reason_mask_)
    return false;
  return last_action_time_s_ >= 0.0;
}

DecisionCommand DecisionCore::makeCommand(const ActionCandidate &candidate,
                                           double now_s)
{
  DecisionCommand command;
  command.decision_session = decision_session_;
  command.mission_id = mission_id_;
  command.command_id = next_command_id_++;
  command.action = candidate.action;
  command.target = candidate.target;
  command.affected = candidate.affected;
  command.profile = candidate.profile;
  command.target_generation = candidate.generation;
  command.reason_mask = candidate.reason_mask;
  command.issued_at_s = now_s;
  command.valid_until_s = now_s + policy_.command_validity_s;
  command.ack_deadline_s =
      now_s + (candidate.action == Action::RECOVER_MODULE
                   ? policy_.recovery_ack_timeout_s
                   : policy_.action_ack_timeout_s);
  command.requires_ack = candidate.requires_ack;
  return command;
}

bool DecisionCore::tick(double now_s, DecisionCommand &command)
{
  updateHealth(now_s);
  ActionCandidate candidate =
      arbiter_.select(snapshot_, hfsm_.state(), policy_, now_s);

  if (candidate.action == Action::RECOVER_MODULE &&
      recovery_lockout_session_.count(candidate.affected) != 0)
    candidate = ActionCandidate{};

  if (candidate.action == Action::NONE && reselect_after_planner_recovery_)
  {
    candidate.action = Action::RESELECT_GOAL;
    candidate.target = Source::EXPLORER;
    candidate.reason_mask = MODULE_PROCESS_EXITED;
    candidate.requires_ack = true;
  }

  if (candidate.action == Action::NONE &&
      last_action_ == Action::REDUCE_BUDGET &&
      last_profile_ != Profile::NORMAL)
  {
    candidate.action = Action::REDUCE_BUDGET;
    candidate.target = Source::EXPLORER;
    candidate.profile = Profile::NORMAL;
  }

  if (action_tracker_.timedOut(now_s))
  {
    const DecisionCommand timed_out = action_tracker_.pending();
    ActionAck timeout_ack;
    timeout_ack.decision_session = timed_out.decision_session;
    timeout_ack.command_id = timed_out.command_id;
    timeout_ack.source = timed_out.target;
    timeout_ack.state = AckState::TIMED_OUT;
    timeout_ack.received_at_s = now_s;
    timeout_ack.reason_mask = ACTION_ACK_TIMEOUT;
    ingestAck(timeout_ack);
    if (timed_out.action == Action::HOLD)
    {
      candidate.action = Action::EMERGENCY;
      candidate.target = Source::PX4;
      candidate.reason_mask |= ACTION_ACK_TIMEOUT;
      candidate.requires_ack = true;
      candidate.consumes_event = false;
    }
    else if (ActionTracker::priority(candidate.action) <
             ActionTracker::priority(Action::HOLD))
    {
      candidate.action = timed_out.action == Action::HOLD
                             ? Action::EMERGENCY
                             : Action::HOLD;
      candidate.target = Source::PX4;
      candidate.reason_mask |= ACTION_ACK_TIMEOUT;
      candidate.requires_ack = true;
      candidate.consumes_event = false;
    }
  }

  if (candidate.action == Action::NONE)
  {
    last_action_ = Action::NONE;
    return false;
  }
  if (!action_tracker_.canPreempt(candidate.action) ||
      sameAsLast(candidate, now_s))
    return false;
  if (last_action_ != Action::NONE && last_action_time_s_ >= 0.0 &&
      now_s - last_action_time_s_ < policy_.action_min_hold_s &&
      ActionTracker::priority(candidate.action) <=
          ActionTracker::priority(last_action_))
    return false;

  command = makeCommand(candidate, now_s);
  if (candidate.action == Action::RESELECT_GOAL &&
      reselect_after_planner_recovery_)
    reselect_after_planner_recovery_ = false;
  if (action_tracker_.hasPending()) action_tracker_.clear();
  action_tracker_.start(command);
  hfsm_.onCommand(command);
  arbiter_.consume(candidate);
  last_action_ = candidate.action;
  last_profile_ = candidate.profile;
  last_generation_ = candidate.generation;
  last_affected_ = candidate.affected;
  last_reason_mask_ = candidate.reason_mask;
  last_action_time_s_ = now_s;
  return true;
}

}  // namespace daib_decision
