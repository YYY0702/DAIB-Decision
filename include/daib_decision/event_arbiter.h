#pragma once

#include <deque>

#include "daib_decision/health_snapshot.h"

namespace daib_decision
{

struct ActionCandidate
{
  Action action = Action::NONE;
  Source target = Source::UNKNOWN;
  Source affected = Source::UNKNOWN;
  Profile profile = Profile::NORMAL;
  std::uint64_t generation = 0;
  std::uint64_t reason_mask = FAULT_NONE;
  bool requires_ack = false;
  bool consumes_event = false;
  Source event_source = Source::UNKNOWN;
  std::uint64_t event_session = 0;
  std::uint64_t event_sequence = 0;
};

class EventArbiter
{
public:
  IngestResult ingest(const Event &event);
  ActionCandidate select(const HealthSnapshot &snapshot,
                         const DecisionState &state,
                         const DecisionPolicy &policy,
                         double now_s);
  void consume(const ActionCandidate &candidate);

private:
  std::deque<Event> events_;
  std::map<Source, Event> latest_by_source_;
  std::uint32_t blocked_count_ = 0;

  void prune(double now_s);
  static ActionCandidate fromEvent(const Event &event, Action action,
                                   Source target, bool requires_ack);
};

}  // namespace daib_decision
