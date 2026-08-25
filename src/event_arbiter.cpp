#include "daib_decision/event_arbiter.h"

#include <algorithm>
#include <cmath>

namespace daib_decision
{

IngestResult EventArbiter::ingest(const Event &event)
{
  if (event.source == Source::UNKNOWN)
    return IngestResult::REJECTED_UNKNOWN_SOURCE;
  if (!std::isfinite(event.received_at_s) || event.received_at_s < 0.0 ||
      !std::isfinite(event.valid_for_s) || event.valid_for_s < 0.0)
    return IngestResult::REJECTED_INVALID_TIME;
  const auto previous_iter = latest_by_source_.find(event.source);
  if (previous_iter != latest_by_source_.end())
  {
    const Event &previous = previous_iter->second;
    if (event.session < previous.session)
      return IngestResult::REJECTED_OLD_SESSION;
    if (event.session == previous.session && event.sequence <= previous.sequence)
      return IngestResult::REJECTED_DUPLICATE_OR_REORDERED;
    if (event.session > previous.session)
      events_.erase(
          std::remove_if(events_.begin(), events_.end(),
                         [&event](const Event &queued) {
                           return queued.source == event.source;
                         }),
          events_.end());
  }
  latest_by_source_[event.source] = event;
  events_.push_back(event);
  if (event.type == EventType::GOAL_BLOCKED ||
      event.type == EventType::GOAL_STALLED)
    ++blocked_count_;
  return IngestResult::ACCEPTED;
}

void EventArbiter::prune(double now_s)
{
  events_.erase(
      std::remove_if(events_.begin(), events_.end(),
                     [now_s](const Event &event) {
                       return event.valid_for_s > 0.0 &&
                              now_s - event.received_at_s > event.valid_for_s;
                     }),
      events_.end());
}

ActionCandidate EventArbiter::fromEvent(const Event &event, Action action,
                                        Source target, bool requires_ack)
{
  ActionCandidate candidate;
  candidate.action = action;
  candidate.target = target;
  candidate.affected = event.affected;
  candidate.generation = event.generation;
  candidate.reason_mask = event.reason_mask;
  candidate.requires_ack = requires_ack;
  candidate.consumes_event = true;
  candidate.event_source = event.source;
  candidate.event_session = event.session;
  candidate.event_sequence = event.sequence;
  return candidate;
}

ActionCandidate EventArbiter::select(const HealthSnapshot &snapshot,
                                     const DecisionState &state,
                                     const DecisionPolicy &policy,
                                     double now_s)
{
  prune(now_s);

  // Operator emergency and PX4 failsafe always outrank autonomous task logic.
  for (const Event &event : events_)
    if (event.type == EventType::OPERATOR_EMERGENCY)
      return fromEvent(event, Action::EMERGENCY, Source::PX4, true);

  ModuleStatus px4;
  const bool px4_fresh = snapshot.fresh(Source::PX4, now_s, policy.px4_timeout_s);
  if (policy.require_px4 &&
      (!px4_fresh || !snapshot.get(Source::PX4, px4) || !px4.ready ||
       px4.health == HealthLevel::FAULT ||
       (px4.fault_mask & (PX4_DISCONNECTED | PX4_FAILSAFE)) != 0))
  {
    ActionCandidate candidate;
    candidate.action = Action::EMERGENCY;
    candidate.target = Source::PX4;
    candidate.reason_mask = !px4_fresh ? PX4_DISCONNECTED : px4.fault_mask;
    candidate.requires_ack = true;
    return candidate;
  }

  for (const Event &event : events_)
  {
    if (event.type == EventType::OPERATOR_LAND)
      return fromEvent(event, Action::LAND, Source::PX4, true);
    if (event.type == EventType::OPERATOR_RETURN_HOME)
      return fromEvent(event, Action::RETURN_HOME, Source::PX4, true);
    if (event.type == EventType::OPERATOR_HOLD)
      return fromEvent(event, Action::HOLD, Source::PX4, true);
  }

  ModuleStatus livo;
  const bool livo_fresh = snapshot.fresh(Source::LIVO, now_s, policy.livo_timeout_s);
  if (!livo_fresh || !snapshot.get(Source::LIVO, livo) || !livo.ready ||
      livo.health == HealthLevel::FAULT ||
      (livo.fault_mask & ODOM_STALE) != 0)
  {
    ActionCandidate candidate;
    candidate.action = Action::HOLD;
    candidate.target = Source::PX4;
    candidate.reason_mask = !livo_fresh ? ODOM_STALE : livo.fault_mask;
    candidate.requires_ack = true;
    return candidate;
  }

  if (state.mission == MissionState::RETURN_HOME)
  {
    ActionCandidate candidate;
    candidate.action = Action::RETURN_HOME;
    candidate.target = Source::PX4;
    candidate.requires_ack = true;
    return candidate;
  }
  if (state.mission == MissionState::LAND)
  {
    ActionCandidate candidate;
    candidate.action = Action::LAND;
    candidate.target = Source::PX4;
    candidate.requires_ack = true;
    return candidate;
  }

  if (state.mission == MissionState::EXPLORE)
  {
    ModuleStatus explorer;
    const bool explorer_fresh =
        snapshot.fresh(Source::EXPLORER, now_s, policy.explorer_timeout_s);
    if (!explorer_fresh || !snapshot.get(Source::EXPLORER, explorer) ||
        !explorer.ready || explorer.health == HealthLevel::FAULT ||
        (explorer.fault_mask & EXPLORER_STALE) != 0)
    {
      ActionCandidate candidate;
      const bool recovery_authorized =
          state.execution == ExecutionState::HOLD;
      candidate.action = recovery_authorized ? Action::RECOVER_MODULE
                                             : Action::HOLD;
      candidate.target = recovery_authorized ? Source::SUPERVISOR
                                             : Source::PX4;
      candidate.affected = recovery_authorized ? Source::EXPLORER
                                               : Source::UNKNOWN;
      candidate.reason_mask =
          !explorer_fresh ? EXPLORER_STALE : explorer.fault_mask;
      candidate.requires_ack = true;
      return candidate;
    }

    ModuleStatus planner;
    const bool planner_fresh =
        snapshot.fresh(Source::PLANNER, now_s, policy.planner_timeout_s);
    if (policy.require_planner_during_explore &&
        (!planner_fresh || !snapshot.get(Source::PLANNER, planner) ||
         !planner.ready || planner.health == HealthLevel::FAULT ||
         planner.consecutive_failures >= policy.planner_failure_limit ||
         (planner.fault_mask &
          (PLANNING_CLOUD_STALE | PLANNER_REPEATED_FAILURE |
           TRAJECTORY_INVALID)) != 0))
    {
      ActionCandidate candidate;
      const bool recovery_authorized =
          state.execution == ExecutionState::HOLD;
      candidate.action = recovery_authorized ? Action::RECOVER_MODULE
                                             : Action::HOLD;
      candidate.target = recovery_authorized ? Source::SUPERVISOR
                                             : Source::PX4;
      candidate.affected = recovery_authorized ? Source::PLANNER
                                               : Source::UNKNOWN;
      candidate.reason_mask =
          !planner_fresh ? PLANNING_CLOUD_STALE : planner.fault_mask;
      if (planner.consecutive_failures >= policy.planner_failure_limit)
        candidate.reason_mask |= PLANNER_REPEATED_FAILURE;
      candidate.requires_ack = true;
      return candidate;
    }
  }

  for (const Event &event : events_)
  {
    if (event.type == EventType::TRAJECTORY_INVALID)
      return fromEvent(event, Action::HOLD, Source::PX4, true);
    if (event.type == EventType::ESCAPE_REQUIRED ||
        ((event.type == EventType::GOAL_BLOCKED ||
          event.type == EventType::GOAL_STALLED) &&
         blocked_count_ >= policy.blocked_before_escape))
    {
      ActionCandidate candidate =
          fromEvent(event, Action::ENTER_ESCAPE, Source::EXPLORER, true);
      blocked_count_ = 0;
      return candidate;
    }
    if (event.type == EventType::GOAL_BLOCKED ||
        event.type == EventType::GOAL_STALLED ||
        event.type == EventType::PLANNER_FAILURE)
      return fromEvent(event, Action::RESELECT_GOAL, Source::EXPLORER, true);
    if (event.type == EventType::NO_SAFE_FRONTIER)
      return fromEvent(event, Action::HOLD, Source::PX4, true);
  }

  if (livo.health == HealthLevel::RESOURCE_LIMITED ||
      (livo.fault_mask & LIO_OVERLOAD) != 0)
  {
    ActionCandidate candidate;
    candidate.action = Action::REDUCE_BUDGET;
    candidate.target = Source::EXPLORER;
    candidate.profile = Profile::OVERLOAD;
    candidate.reason_mask = livo.fault_mask | LIO_OVERLOAD;
    return candidate;
  }
  if (livo.health == HealthLevel::DEGRADED ||
      (livo.fault_mask & (GEOMETRY_DEGRADED | CAMERA_LOST)) != 0)
  {
    ActionCandidate candidate;
    candidate.action = Action::REDUCE_BUDGET;
    candidate.target = Source::EXPLORER;
    candidate.profile = Profile::CONSERVATIVE;
    candidate.reason_mask = livo.fault_mask;
    return candidate;
  }

  ModuleStatus peer;
  if (snapshot.get(Source::PEER, peer) &&
      (peer.fault_mask & (PEER_LINK_INTERMITTENT | PEER_LINK_LOST)) != 0)
  {
    ActionCandidate candidate;
    candidate.action = Action::REDUCE_BUDGET;
    candidate.target = Source::EXPLORER;
    candidate.profile = Profile::CONSERVATIVE;
    candidate.reason_mask = peer.fault_mask;
    return candidate;
  }

  for (const Event &event : events_)
    if (state.mission == MissionState::EXPLORE &&
        event.type == EventType::GOAL_AVAILABLE &&
        event.generation > state.authorized_generation)
      return fromEvent(event, Action::ALLOW_GOAL, Source::PLANNER, true);

  return ActionCandidate{};
}

void EventArbiter::consume(const ActionCandidate &candidate)
{
  if (!candidate.consumes_event) return;
  events_.erase(
      std::remove_if(events_.begin(), events_.end(),
                     [&candidate](const Event &event) {
                       return event.source == candidate.event_source &&
                              event.session == candidate.event_session &&
                              event.sequence == candidate.event_sequence;
                     }),
      events_.end());
}

}  // namespace daib_decision
