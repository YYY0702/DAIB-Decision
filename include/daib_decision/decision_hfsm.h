#pragma once

#include "daib_decision/types.h"

namespace daib_decision
{

class DecisionHfsm
{
public:
  const DecisionState &state() const { return state_; }
  void setIdentity(std::uint64_t decision_session, std::uint64_t mission_id);
  void updateHealth(HealthLevel health, std::uint64_t fault_mask);
  void onEvent(EventType event);
  void onCommand(const DecisionCommand &command);
  void onAck(const DecisionCommand &command, const ActionAck &ack);

private:
  DecisionState state_;
};

}  // namespace daib_decision
