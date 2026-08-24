#pragma once

#include "daib_decision/types.h"

namespace daib_decision
{

class ActionTracker
{
public:
  bool hasPending() const { return pending_; }
  const DecisionCommand &pending() const { return command_; }
  void start(const DecisionCommand &command);
  bool acknowledge(const ActionAck &ack);
  bool timedOut(double now_s) const;
  bool canPreempt(Action action) const;
  void clear();

  static int priority(Action action);

private:
  bool pending_ = false;
  DecisionCommand command_;
};

}  // namespace daib_decision
