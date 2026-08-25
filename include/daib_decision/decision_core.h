#pragma once

#include <map>

#include "daib_decision/action_tracker.h"
#include "daib_decision/decision_hfsm.h"
#include "daib_decision/event_arbiter.h"

namespace daib_decision
{

class DecisionCore
{
public:
  explicit DecisionCore(const DecisionPolicy &policy = DecisionPolicy{},
                        std::uint64_t decision_session = 1,
                        std::uint64_t mission_id = 0);

  IngestResult ingestStatus(const ModuleStatus &status);
  IngestResult ingestEvent(const Event &event);
  bool ingestAck(const ActionAck &ack);
  bool tick(double now_s, DecisionCommand &command);

  const DecisionState &state() const { return hfsm_.state(); }
  const HealthSnapshot &snapshot() const { return snapshot_; }

private:
  DecisionPolicy policy_;
  HealthSnapshot snapshot_;
  EventArbiter arbiter_;
  ActionTracker action_tracker_;
  DecisionHfsm hfsm_;
  std::uint64_t next_command_id_ = 1;
  std::uint64_t decision_session_ = 1;
  std::uint64_t mission_id_ = 0;
  Action last_action_ = Action::NONE;
  Profile last_profile_ = Profile::NORMAL;
  std::uint64_t last_generation_ = 0;
  Source last_affected_ = Source::UNKNOWN;
  std::uint64_t last_reason_mask_ = FAULT_NONE;
  std::map<Source, std::uint64_t> recovery_lockout_session_;
  bool reselect_after_planner_recovery_ = false;
  double last_action_time_s_ = -1.0;

  void updateHealth(double now_s);
  bool sameAsLast(const ActionCandidate &candidate, double now_s) const;
  DecisionCommand makeCommand(const ActionCandidate &candidate,
                              double now_s);
};

}  // namespace daib_decision
