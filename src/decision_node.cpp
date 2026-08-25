#include <algorithm>
#include <memory>

#include <ros/ros.h>

#include <daib_decision/DaibActionAck.h>
#include <daib_decision/DaibDecisionCommand.h>
#include <daib_decision/DaibDecisionState.h>
#include <daib_decision/DaibEvent.h>
#include <daib_decision/DaibModuleStatus.h>

#include "daib_decision/decision_core.h"

namespace daib_decision
{

class DecisionNode
{
public:
  DecisionNode() : private_nh_("~")
  {
    DecisionPolicy policy;
    readPolicy(policy);
    decision_session_ = ros::WallTime::now().toNSec();
    private_nh_.param("mission_id", mission_id_, mission_id_);
    core_.reset(new DecisionCore(policy, decision_session_, mission_id_));

    status_sub_ = nh_.subscribe(status_topic_, 50,
                                &DecisionNode::statusCallback, this);
    event_sub_ = nh_.subscribe(event_topic_, 50,
                               &DecisionNode::eventCallback, this);
    ack_sub_ = nh_.subscribe(ack_topic_, 20,
                             &DecisionNode::ackCallback, this);
    // Commands are intentionally not latched: an old safety or goal command
    // must never be replayed to a restarted consumer.
    command_pub_ = nh_.advertise<DaibDecisionCommand>(command_topic_, 10, false);
    state_pub_ = nh_.advertise<DaibDecisionState>(state_topic_, 10, true);
    timer_ = nh_.createWallTimer(ros::WallDuration(1.0 / decision_rate_hz_),
                                 &DecisionNode::timerCallback, this);
    ROS_INFO_STREAM("[ DAIB-Decision ] rate=" << decision_rate_hz_
                    << " Hz, status=" << status_topic_
                    << ", event=" << event_topic_
                    << ", command=" << command_topic_);
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber status_sub_;
  ros::Subscriber event_sub_;
  ros::Subscriber ack_sub_;
  ros::Publisher command_pub_;
  ros::Publisher state_pub_;
  ros::WallTimer timer_;
  std::unique_ptr<DecisionCore> core_;
  double decision_rate_hz_ = 20.0;
  std::string status_topic_ = "/daib_decision/module_status";
  std::string event_topic_ = "/daib_decision/event";
  std::string ack_topic_ = "/daib_decision/action_ack";
  std::string command_topic_ = "/daib_decision/command";
  std::string state_topic_ = "/daib_decision/state";
  std::uint64_t decision_session_ = 0;
  std::uint64_t mission_id_ = 0;

  void readPolicy(DecisionPolicy &policy)
  {
    private_nh_.param("decision_rate_hz", decision_rate_hz_, decision_rate_hz_);
    private_nh_.param("topics/module_status", status_topic_, status_topic_);
    private_nh_.param("topics/event", event_topic_, event_topic_);
    private_nh_.param("topics/action_ack", ack_topic_, ack_topic_);
    private_nh_.param("topics/command", command_topic_, command_topic_);
    private_nh_.param("topics/state", state_topic_, state_topic_);
    private_nh_.param("policy/livo_timeout_s", policy.livo_timeout_s,
                      policy.livo_timeout_s);
    private_nh_.param("policy/explorer_timeout_s", policy.explorer_timeout_s,
                      policy.explorer_timeout_s);
    private_nh_.param("policy/planner_timeout_s", policy.planner_timeout_s,
                      policy.planner_timeout_s);
    private_nh_.param("policy/px4_timeout_s", policy.px4_timeout_s,
                      policy.px4_timeout_s);
    private_nh_.param("policy/peer_timeout_s", policy.peer_timeout_s,
                      policy.peer_timeout_s);
    private_nh_.param("policy/command_validity_s", policy.command_validity_s,
                      policy.command_validity_s);
    private_nh_.param("policy/action_ack_timeout_s",
                      policy.action_ack_timeout_s,
                      policy.action_ack_timeout_s);
    private_nh_.param("policy/recovery_ack_timeout_s",
                      policy.recovery_ack_timeout_s,
                      policy.recovery_ack_timeout_s);
    private_nh_.param("policy/action_min_hold_s", policy.action_min_hold_s,
                      policy.action_min_hold_s);
    int planner_failure_limit = static_cast<int>(policy.planner_failure_limit);
    int blocked_before_escape = static_cast<int>(policy.blocked_before_escape);
    private_nh_.param("policy/planner_failure_limit", planner_failure_limit,
                      planner_failure_limit);
    private_nh_.param("policy/blocked_before_escape", blocked_before_escape,
                      blocked_before_escape);
    policy.planner_failure_limit =
        static_cast<std::uint32_t>(std::max(1, planner_failure_limit));
    policy.blocked_before_escape =
        static_cast<std::uint32_t>(std::max(1, blocked_before_escape));
    private_nh_.param("policy/require_px4", policy.require_px4,
                      policy.require_px4);
    private_nh_.param("policy/require_planner_during_explore",
                      policy.require_planner_during_explore,
                      policy.require_planner_during_explore);
    decision_rate_hz_ = std::max(1.0, decision_rate_hz_);
  }

  void statusCallback(const DaibModuleStatusConstPtr &message)
  {
    ModuleStatus status;
    status.source = static_cast<Source>(message->source);
    status.session = message->session;
    status.sequence = message->sequence;
    status.received_at_s = ros::WallTime::now().toSec();
    status.valid_for_s = message->valid_for_s;
    status.health = static_cast<HealthLevel>(message->health);
    status.fault_mask = message->fault_mask;
    status.ready = message->ready;
    status.generation = message->generation;
    status.trajectory_valid = message->trajectory_valid;
    status.consecutive_failures = message->consecutive_failures;
    status.metric_primary = message->metric_primary;
    status.metric_secondary = message->metric_secondary;
    const IngestResult result = core_->ingestStatus(status);
    if (result != IngestResult::ACCEPTED)
      ROS_WARN_STREAM_THROTTLE(1.0, "[ DAIB-Decision ] rejected status from "
                                       << static_cast<int>(message->source)
                                       << ", result="
                                       << static_cast<int>(result));
  }

  void eventCallback(const DaibEventConstPtr &message)
  {
    Event event;
    event.source = static_cast<Source>(message->source);
    event.type = static_cast<EventType>(message->event_type);
    event.session = message->session;
    event.sequence = message->sequence;
    event.received_at_s = ros::WallTime::now().toSec();
    event.valid_for_s = message->valid_for_s;
    event.generation = message->generation;
    event.affected = static_cast<Source>(message->affected_source);
    event.reason_mask = message->reason_mask;
    const IngestResult result = core_->ingestEvent(event);
    if (result != IngestResult::ACCEPTED)
      ROS_WARN_STREAM_THROTTLE(1.0, "[ DAIB-Decision ] rejected event type="
                                       << message->event_type << ", result="
                                       << static_cast<int>(result));
  }

  void ackCallback(const DaibActionAckConstPtr &message)
  {
    ActionAck ack;
    ack.decision_session = message->decision_session;
    ack.command_id = message->command_id;
    ack.source = static_cast<Source>(message->source);
    ack.state = static_cast<AckState>(message->ack_state);
    ack.received_at_s = ros::WallTime::now().toSec();
    ack.reason_mask = message->reason_mask;
    if (!core_->ingestAck(ack))
      ROS_WARN_STREAM_THROTTLE(1.0, "[ DAIB-Decision ] unmatched ack command="
                                       << message->command_id);
  }

  void publishCommand(const DecisionCommand &command)
  {
    DaibDecisionCommand message;
    message.header.stamp = ros::Time::now();
    message.decision_session = command.decision_session;
    message.mission_id = command.mission_id;
    message.command_id = command.command_id;
    message.action = static_cast<std::uint8_t>(command.action);
    message.target_source = static_cast<std::uint8_t>(command.target);
    message.affected_source = static_cast<std::uint8_t>(command.affected);
    message.profile = static_cast<std::uint8_t>(command.profile);
    message.target_generation = command.target_generation;
    message.reason_mask = command.reason_mask;
    message.valid_until = message.header.stamp + ros::Duration(std::max(
        0.0, command.valid_until_s - command.issued_at_s));
    message.ack_deadline = message.header.stamp + ros::Duration(std::max(
        0.0, command.ack_deadline_s - command.issued_at_s));
    message.requires_ack = command.requires_ack;
    command_pub_.publish(message);
    ROS_WARN_STREAM("[ DAIB-Decision ] command=" << toString(command.action)
                    << ", id=" << command.command_id
                    << ", affected=" << toString(command.affected)
                    << ", generation=" << command.target_generation
                    << ", reason_mask=" << command.reason_mask);
  }

  void publishState()
  {
    const DecisionState &state = core_->state();
    DaibDecisionState message;
    message.header.stamp = ros::Time::now();
    message.decision_session = state.decision_session;
    message.mission_id = state.mission_id;
    message.mission_state = static_cast<std::uint8_t>(state.mission);
    message.execution_state = static_cast<std::uint8_t>(state.execution);
    message.health_state = static_cast<std::uint8_t>(state.health);
    message.fault_mask = state.fault_mask;
    message.authorized_generation = state.authorized_generation;
    message.pending_command_id = state.pending_command_id;
    message.transition_summary =
        std::string(toString(state.mission)) + "/" +
        toString(state.execution) + "/" + toString(state.health);
    state_pub_.publish(message);
  }

  void timerCallback(const ros::WallTimerEvent &)
  {
    DecisionCommand command;
    if (core_->tick(ros::WallTime::now().toSec(), command))
      publishCommand(command);
    publishState();
  }
};

}  // namespace daib_decision

int main(int argc, char **argv)
{
  ros::init(argc, argv, "daib_decision");
  daib_decision::DecisionNode node;
  ros::spin();
  return 0;
}
