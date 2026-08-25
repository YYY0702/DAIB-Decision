#include <cstdlib>
#include <iostream>
#include <string>

#include "daib_decision/decision_core.h"

using namespace daib_decision;

namespace
{

int failures = 0;

void check(bool condition, const std::string &message)
{
  if (condition) return;
  ++failures;
  std::cerr << "FAIL: " << message << '\n';
}

ModuleStatus status(Source source, std::uint64_t sequence, double now,
                    HealthLevel health = HealthLevel::NOMINAL)
{
  ModuleStatus value;
  value.source = source;
  value.session = 1;
  value.sequence = sequence;
  value.received_at_s = now;
  value.valid_for_s = 10.0;
  value.health = health;
  value.ready = true;
  value.trajectory_valid = true;
  return value;
}

Event event(Source source, EventType type, std::uint64_t sequence, double now,
            std::uint64_t generation = 0)
{
  Event value;
  value.source = source;
  value.type = type;
  value.session = 1;
  value.sequence = sequence;
  value.received_at_s = now;
  value.valid_for_s = 10.0;
  value.generation = generation;
  return value;
}

void makeExploring(DecisionCore &core, double now)
{
  core.ingestStatus(status(Source::EXPLORER, 1, now));
  check(core.ingestEvent(event(Source::SUPERVISOR, EventType::MISSION_START,
                               1, now)) == IngestResult::ACCEPTED,
        "mission start accepted");
  check(core.ingestEvent(event(Source::SUPERVISOR,
                               EventType::TAKEOFF_CONFIRMED, 2, now)) ==
            IngestResult::ACCEPTED,
        "takeoff confirmation accepted");
  check(core.state().mission == MissionState::EXPLORE,
        "mission reaches EXPLORE");
}

void testStatusOrdering()
{
  HealthSnapshot snapshot;
  ModuleStatus first = status(Source::LIVO, 5, 1.0);
  check(snapshot.ingest(first) == IngestResult::ACCEPTED,
        "first status accepted");
  ModuleStatus duplicate = first;
  check(snapshot.ingest(duplicate) ==
            IngestResult::REJECTED_DUPLICATE_OR_REORDERED,
        "duplicate status rejected");
  ModuleStatus old_session = first;
  old_session.session = 0;
  old_session.sequence = 100;
  check(snapshot.ingest(old_session) == IngestResult::REJECTED_OLD_SESSION,
        "old session rejected");
  ModuleStatus restarted = first;
  restarted.session = 2;
  restarted.sequence = 1;
  check(snapshot.ingest(restarted) == IngestResult::ACCEPTED,
        "new session can restart sequence");
}

void testGoalAuthorizationAndAck()
{
  DecisionCore core;
  core.ingestStatus(status(Source::LIVO, 1, 0.0));
  core.ingestStatus(status(Source::PX4, 1, 0.0));
  core.ingestStatus(status(Source::PLANNER, 1, 0.0));
  makeExploring(core, 0.0);
  core.ingestEvent(event(Source::EXPLORER, EventType::GOAL_AVAILABLE, 1,
                         0.0, 7));
  DecisionCommand command;
  check(core.tick(0.1, command), "goal produces a command");
  check(command.action == Action::ALLOW_GOAL, "goal is authorized");
  check(command.target_generation == 7, "authorized generation is preserved");
  check(core.state().execution == ExecutionState::AUTHORIZE_GOAL,
        "execution waits for goal ack");
  ActionAck ack;
  ack.decision_session = command.decision_session;
  ack.command_id = command.command_id;
  ack.source = Source::PLANNER;
  ack.state = AckState::SUCCEEDED;
  ack.received_at_s = 0.2;
  ActionAck stale_ack = ack;
  stale_ack.decision_session = command.decision_session - 1;
  check(!core.ingestAck(stale_ack), "ack from old Decision session rejected");
  check(core.ingestAck(ack), "matching ack accepted");
  check(core.state().authorized_generation == 7,
        "ack commits authorized generation");
  check(core.state().execution == ExecutionState::EXECUTE,
        "successful goal ack enters EXECUTE");
}

void testSafetyOutranksTaskProgress()
{
  DecisionCore core;
  core.ingestStatus(status(Source::LIVO, 1, 0.0));
  core.ingestStatus(status(Source::PX4, 1, 0.0));
  core.ingestStatus(status(Source::PLANNER, 1, 0.0));
  makeExploring(core, 0.0);
  core.ingestEvent(event(Source::EXPLORER, EventType::GOAL_BLOCKED, 1,
                         0.0, 3));
  ModuleStatus failed_livo = status(Source::LIVO, 2, 0.1, HealthLevel::FAULT);
  failed_livo.fault_mask = ODOM_STALE;
  failed_livo.ready = false;
  core.ingestStatus(failed_livo);
  DecisionCommand command;
  check(core.tick(0.2, command), "fault produces a command");
  check(command.action == Action::HOLD,
        "lost odometry outranks blocked goal reselection");
  check((command.reason_mask & ODOM_STALE) != 0,
        "hold preserves odometry fault reason");
}

void testResourceProfile()
{
  DecisionCore core;
  ModuleStatus livo = status(Source::LIVO, 1, 0.0,
                             HealthLevel::RESOURCE_LIMITED);
  livo.fault_mask = LIO_OVERLOAD;
  core.ingestStatus(livo);
  core.ingestStatus(status(Source::PX4, 1, 0.0));
  DecisionCommand command;
  check(core.tick(0.1, command), "overload produces a profile command");
  check(command.action == Action::REDUCE_BUDGET,
        "overload sheds non-critical budget");
  check(command.profile == Profile::OVERLOAD,
        "overload profile is explicit");

  ModuleStatus recovered = status(Source::LIVO, 2, 1.0);
  core.ingestStatus(recovered);
  core.ingestStatus(status(Source::PX4, 2, 1.0));
  DecisionCommand normal;
  check(core.tick(1.1, normal), "recovery emits a normal profile");
  check(normal.action == Action::REDUCE_BUDGET &&
            normal.profile == Profile::NORMAL,
        "normal profile is restored explicitly");
}

void testHoldAckTimeoutEscalates()
{
  DecisionPolicy policy;
  policy.action_ack_timeout_s = 0.5;
  DecisionCore core(policy);
  ModuleStatus livo = status(Source::LIVO, 1, 0.0, HealthLevel::FAULT);
  livo.ready = false;
  livo.fault_mask = ODOM_STALE;
  core.ingestStatus(livo);
  core.ingestStatus(status(Source::PX4, 1, 0.0));
  DecisionCommand hold;
  check(core.tick(0.1, hold) && hold.action == Action::HOLD,
        "initial odom fault requests hold");
  DecisionCommand escalation;
  check(core.tick(0.7, escalation), "hold ack timeout produces escalation");
  check(escalation.action == Action::EMERGENCY,
        "unacknowledged hold escalates to emergency");
  check((escalation.reason_mask & ACTION_ACK_TIMEOUT) != 0,
        "escalation records ack timeout");
}

void testRepeatedBlockageEntersEscape()
{
  DecisionPolicy policy;
  policy.blocked_before_escape = 2;
  DecisionCore core(policy);
  core.ingestStatus(status(Source::LIVO, 1, 0.0));
  core.ingestStatus(status(Source::PX4, 1, 0.0));
  core.ingestStatus(status(Source::PLANNER, 1, 0.0));
  makeExploring(core, 0.0);
  core.ingestEvent(event(Source::EXPLORER, EventType::GOAL_BLOCKED, 1,
                         0.0, 4));
  core.ingestEvent(event(Source::EXPLORER, EventType::GOAL_STALLED, 2,
                         0.1, 4));
  DecisionCommand command;
  check(core.tick(0.2, command), "repeated blockage produces command");
  check(command.action == Action::ENTER_ESCAPE,
        "repeated blockage escalates to escape");
}

void testHoldThenRecoversExplorerThroughSupervisor()
{
  DecisionPolicy policy;
  policy.action_min_hold_s = 0.0;
  policy.recovery_ack_timeout_s = 45.0;
  DecisionCore core(policy);
  core.ingestStatus(status(Source::LIVO, 1, 0.0));
  core.ingestStatus(status(Source::PX4, 1, 0.0));
  core.ingestStatus(status(Source::PLANNER, 1, 0.0));
  makeExploring(core, 0.0);

  core.ingestEvent(event(Source::EXPLORER, EventType::GOAL_AVAILABLE, 1,
                         0.05, 7));
  DecisionCommand initial_goal;
  check(core.tick(0.1, initial_goal) &&
            initial_goal.action == Action::ALLOW_GOAL,
        "initial Explorer generation is authorized");
  ActionAck goal_ack;
  goal_ack.decision_session = initial_goal.decision_session;
  goal_ack.command_id = initial_goal.command_id;
  goal_ack.source = Source::PLANNER;
  goal_ack.state = AckState::SUCCEEDED;
  goal_ack.received_at_s = 0.15;
  check(core.ingestAck(goal_ack), "initial goal acknowledgement accepted");
  check(core.state().authorized_generation == 7,
        "old Explorer generation is recorded");

  ModuleStatus failed_explorer =
      status(Source::EXPLORER, 2, 0.2, HealthLevel::FAULT);
  failed_explorer.ready = false;
  failed_explorer.fault_mask = EXPLORER_STALE;
  core.ingestStatus(failed_explorer);

  DecisionCommand hold;
  check(core.tick(0.25, hold), "stale explorer first produces HOLD");
  check(hold.action == Action::HOLD && hold.target == Source::PX4,
        "explorer is isolated only after flight HOLD");
  ActionAck hold_ack;
  hold_ack.decision_session = hold.decision_session;
  hold_ack.command_id = hold.command_id;
  hold_ack.source = Source::PX4;
  hold_ack.state = AckState::SUCCEEDED;
  hold_ack.received_at_s = 0.3;
  check(core.ingestAck(hold_ack), "PX4 HOLD acknowledgement accepted");

  DecisionCommand recover;
  check(core.tick(0.35, recover), "held aircraft authorizes recovery");
  check(recover.action == Action::RECOVER_MODULE,
        "recovery action is explicit");
  check(recover.target == Source::SUPERVISOR &&
            recover.affected == Source::EXPLORER,
        "Supervisor executes recovery for Explorer");
  check(recover.ack_deadline_s - recover.issued_at_s ==
            policy.recovery_ack_timeout_s,
        "recovery uses the extended acknowledgement deadline");

  ModuleStatus restarted_explorer = status(Source::EXPLORER, 1, 0.4);
  restarted_explorer.session = 2;
  core.ingestStatus(restarted_explorer);
  ActionAck recovery_ack;
  recovery_ack.decision_session = recover.decision_session;
  recovery_ack.command_id = recover.command_id;
  recovery_ack.source = Source::SUPERVISOR;
  recovery_ack.state = AckState::SUCCEEDED;
  recovery_ack.received_at_s = 0.45;
  check(core.ingestAck(recovery_ack), "Supervisor recovery ack accepted");
  check(core.state().authorized_generation == 0,
        "Explorer restart resets session-local generation authorization");

  Event restarted_goal =
      event(Source::EXPLORER, EventType::GOAL_AVAILABLE, 1, 0.5, 1);
  restarted_goal.session = 2;
  core.ingestEvent(restarted_goal);
  DecisionCommand reauthorized;
  check(core.tick(0.55, reauthorized) &&
            reauthorized.action == Action::ALLOW_GOAL &&
            reauthorized.target_generation == 1,
        "new Explorer session can authorize generation one");
}

void testPlannerRecoveryRequestsFreshGoal()
{
  DecisionPolicy policy;
  policy.action_min_hold_s = 0.0;
  DecisionCore core(policy);
  core.ingestStatus(status(Source::LIVO, 1, 0.0));
  core.ingestStatus(status(Source::PX4, 1, 0.0));
  core.ingestStatus(status(Source::PLANNER, 1, 0.0));
  makeExploring(core, 0.0);

  ModuleStatus failed_planner =
      status(Source::PLANNER, 2, 0.1, HealthLevel::FAULT);
  failed_planner.ready = false;
  failed_planner.fault_mask = PLANNER_REPEATED_FAILURE;
  core.ingestStatus(failed_planner);
  DecisionCommand hold;
  check(core.tick(0.2, hold) && hold.action == Action::HOLD,
        "planner fault first requests HOLD");
  ActionAck hold_ack;
  hold_ack.decision_session = hold.decision_session;
  hold_ack.command_id = hold.command_id;
  hold_ack.source = Source::PX4;
  hold_ack.state = AckState::SUCCEEDED;
  hold_ack.received_at_s = 0.25;
  core.ingestAck(hold_ack);

  DecisionCommand recover;
  check(core.tick(0.3, recover) &&
            recover.action == Action::RECOVER_MODULE &&
            recover.affected == Source::PLANNER,
        "Supervisor is authorized to recover Planner");
  ModuleStatus restarted_planner = status(Source::PLANNER, 1, 0.35);
  restarted_planner.session = 2;
  core.ingestStatus(restarted_planner);
  ActionAck recovery_ack;
  recovery_ack.decision_session = recover.decision_session;
  recovery_ack.command_id = recover.command_id;
  recovery_ack.source = Source::SUPERVISOR;
  recovery_ack.state = AckState::SUCCEEDED;
  recovery_ack.received_at_s = 0.4;
  core.ingestAck(recovery_ack);

  DecisionCommand reselect;
  check(core.tick(0.45, reselect) &&
            reselect.action == Action::RESELECT_GOAL &&
            reselect.target == Source::EXPLORER,
        "Planner recovery forces a fresh Explorer generation");
}

}  // namespace

int main()
{
  testStatusOrdering();
  testGoalAuthorizationAndAck();
  testSafetyOutranksTaskProgress();
  testResourceProfile();
  testHoldAckTimeoutEscalates();
  testRepeatedBlockageEntersEscape();
  testHoldThenRecoversExplorerThroughSupervisor();
  testPlannerRecoveryRequestsFreshGoal();
  if (failures != 0)
  {
    std::cerr << failures << " test assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "All DAIB-Decision core tests passed\n";
  return EXIT_SUCCESS;
}
