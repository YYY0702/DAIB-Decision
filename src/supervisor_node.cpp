#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <daib_decision/DaibActionAck.h>
#include <daib_decision/DaibDecisionCommand.h>
#include <daib_decision/DaibEvent.h>
#include <daib_decision/DaibModuleStatus.h>

#include "daib_decision/types.h"

namespace daib_decision
{
namespace
{

enum class ProcessState
{
  STOPPED,
  RUNNING,
  STOPPING_INT,
  STOPPING_TERM,
  STOPPING_KILL,
  BACKOFF,
  WAIT_READY,
  LOCKOUT
};

struct ObservedStatus
{
  std::uint64_t session = 0;
  std::uint64_t sequence = 0;
  bool ready = false;
  HealthLevel health = HealthLevel::UNKNOWN;
  ros::WallTime received;
};

struct ManagedModule
{
  std::string name;
  Source source = Source::UNKNOWN;
  std::vector<std::string> command;
  bool enabled = true;
  bool restart_allowed = true;
  bool autostart = true;
  double ready_timeout_s = 10.0;

  pid_t pid = -1;
  ProcessState state = ProcessState::STOPPED;
  int restart_attempts = 0;
  bool recovery_active = false;
  std::uint64_t previous_session = 0;
  ros::WallTime deadline;
  ros::WallTime ready_since;
  ros::WallTime stable_since;
};

}  // namespace

class SupervisorNode
{
public:
  SupervisorNode() : private_nh_("~")
  {
    readParameters();
    session_ = ros::WallTime::now().toNSec();
    command_sub_ = nh_.subscribe(command_topic_, 20,
                                 &SupervisorNode::commandCallback, this);
    module_status_sub_ = nh_.subscribe(
        module_status_topic_, 100, &SupervisorNode::moduleStatusCallback, this);
    ack_pub_ = nh_.advertise<DaibActionAck>(ack_topic_, 20, false);
    status_pub_ = nh_.advertise<DaibModuleStatus>(module_status_topic_, 20,
                                                  false);
    event_pub_ = nh_.advertise<DaibEvent>(event_topic_, 20, false);
    timer_ = nh_.createWallTimer(ros::WallDuration(1.0 / rate_hz_),
                                 &SupervisorNode::timerCallback, this);
    status_timer_ = nh_.createWallTimer(
        ros::WallDuration(1.0 / status_rate_hz_),
        &SupervisorNode::statusTimerCallback, this);

    for (auto &entry : modules_)
    {
      ManagedModule &module = entry.second;
      if (module.enabled && module.autostart)
      {
        module.previous_session = latestSession(module.source);
        if (spawn(module))
        {
          module.state = ProcessState::WAIT_READY;
          module.deadline = ros::WallTime::now() +
                            ros::WallDuration(module.ready_timeout_s);
        }
      }
    }
    ROS_INFO_STREAM("[ DAIB-Supervisor ] managed modules=" << modules_.size()
                    << ", rate=" << rate_hz_ << " Hz");
  }

  ~SupervisorNode()
  {
    for (auto &entry : modules_)
    {
      ManagedModule &module = entry.second;
      if (module.pid > 0) signalProcessGroup(module, SIGINT);
    }
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber command_sub_;
  ros::Subscriber module_status_sub_;
  ros::Publisher ack_pub_;
  ros::Publisher status_pub_;
  ros::Publisher event_pub_;
  ros::WallTimer timer_;
  ros::WallTimer status_timer_;

  std::map<Source, ManagedModule> modules_;
  std::map<Source, ObservedStatus> observed_status_;
  double rate_hz_ = 10.0;
  double status_rate_hz_ = 2.0;
  double initial_backoff_s_ = 1.0;
  double backoff_multiplier_ = 2.0;
  double max_backoff_s_ = 30.0;
  double graceful_stop_s_ = 2.0;
  double terminate_stop_s_ = 1.0;
  double stable_run_reset_s_ = 60.0;
  double shadow_ready_s_ = 3.0;
  int max_restart_attempts_ = 3;
  std::string command_topic_ = "/daib_decision/command";
  std::string ack_topic_ = "/daib_decision/action_ack";
  std::string module_status_topic_ = "/daib_decision/module_status";
  std::string event_topic_ = "/daib_decision/event";
  std::uint64_t session_ = 0;
  std::uint64_t status_sequence_ = 0;
  std::uint64_t event_sequence_ = 0;

  bool active_command_ = false;
  std::uint64_t active_decision_session_ = 0;
  std::uint64_t active_command_id_ = 0;
  std::uint64_t last_decision_session_ = 0;
  std::uint64_t last_command_id_ = 0;
  AckState last_terminal_state_ = AckState::PENDING;
  std::uint64_t last_terminal_reason_ = FAULT_NONE;

  static Source parseSource(const XmlRpc::XmlRpcValue &value)
  {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt)
      return static_cast<Source>(static_cast<int>(value));
    const std::string text = static_cast<std::string>(value);
    if (text == "LIVO") return Source::LIVO;
    if (text == "EXPLORER") return Source::EXPLORER;
    if (text == "PLANNER") return Source::PLANNER;
    if (text == "PX4") return Source::PX4;
    if (text == "PEER") return Source::PEER;
    if (text == "SUPERVISOR") return Source::SUPERVISOR;
    return Source::UNKNOWN;
  }

  static std::vector<std::string> parseCommand(
      const XmlRpc::XmlRpcValue &value)
  {
    std::vector<std::string> command;
    if (value.getType() != XmlRpc::XmlRpcValue::TypeArray) return command;
    for (int i = 0; i < value.size(); ++i)
      command.push_back(static_cast<std::string>(value[i]));
    return command;
  }

  void readParameters()
  {
    private_nh_.param("rate_hz", rate_hz_, rate_hz_);
    private_nh_.param("status_rate_hz", status_rate_hz_, status_rate_hz_);
    private_nh_.param("recovery/initial_backoff_s", initial_backoff_s_,
                      initial_backoff_s_);
    private_nh_.param("recovery/backoff_multiplier", backoff_multiplier_,
                      backoff_multiplier_);
    private_nh_.param("recovery/max_backoff_s", max_backoff_s_,
                      max_backoff_s_);
    private_nh_.param("recovery/max_restart_attempts", max_restart_attempts_,
                      max_restart_attempts_);
    private_nh_.param("recovery/stable_run_reset_s", stable_run_reset_s_,
                      stable_run_reset_s_);
    private_nh_.param("recovery/shadow_ready_s", shadow_ready_s_,
                      shadow_ready_s_);
    private_nh_.param("recovery/graceful_stop_s", graceful_stop_s_,
                      graceful_stop_s_);
    private_nh_.param("recovery/terminate_stop_s", terminate_stop_s_,
                      terminate_stop_s_);
    private_nh_.param("topics/command", command_topic_, command_topic_);
    private_nh_.param("topics/action_ack", ack_topic_, ack_topic_);
    private_nh_.param("topics/module_status", module_status_topic_,
                      module_status_topic_);
    private_nh_.param("topics/event", event_topic_, event_topic_);

    rate_hz_ = std::max(1.0, rate_hz_);
    status_rate_hz_ = std::max(0.2, status_rate_hz_);
    initial_backoff_s_ = std::max(0.0, initial_backoff_s_);
    backoff_multiplier_ = std::max(1.0, backoff_multiplier_);
    max_backoff_s_ = std::max(initial_backoff_s_, max_backoff_s_);
    max_restart_attempts_ = std::max(1, max_restart_attempts_);
    shadow_ready_s_ = std::max(0.0, shadow_ready_s_);

    XmlRpc::XmlRpcValue values;
    if (!private_nh_.getParam("modules", values) ||
        values.getType() != XmlRpc::XmlRpcValue::TypeStruct)
    {
      ROS_WARN("[ DAIB-Supervisor ] no managed modules configured");
      return;
    }
    for (auto iter = values.begin(); iter != values.end(); ++iter)
    {
      const std::string name = iter->first;
      XmlRpc::XmlRpcValue &config = iter->second;
      if (config.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
          !config.hasMember("source") || !config.hasMember("command"))
      {
        ROS_ERROR_STREAM("[ DAIB-Supervisor ] invalid module config: "
                         << name);
        continue;
      }
      ManagedModule module;
      module.name = name;
      module.source = parseSource(config["source"]);
      module.command = parseCommand(config["command"]);
      if (config.hasMember("enabled"))
        module.enabled = static_cast<bool>(config["enabled"]);
      if (config.hasMember("restart_allowed"))
        module.restart_allowed =
            static_cast<bool>(config["restart_allowed"]);
      if (config.hasMember("autostart"))
        module.autostart = static_cast<bool>(config["autostart"]);
      if (config.hasMember("ready_timeout_s"))
        module.ready_timeout_s =
            static_cast<double>(config["ready_timeout_s"]);
      module.ready_timeout_s = std::max(0.5, module.ready_timeout_s);
      if (module.source == Source::UNKNOWN || module.command.empty() ||
          modules_.count(module.source) != 0)
      {
        ROS_ERROR_STREAM("[ DAIB-Supervisor ] rejected module config: "
                         << name);
        continue;
      }
      modules_[module.source] = module;
    }
  }

  std::uint64_t latestSession(Source source) const
  {
    const auto iter = observed_status_.find(source);
    return iter == observed_status_.end() ? 0 : iter->second.session;
  }

  bool spawn(ManagedModule &module)
  {
    if (module.command.empty()) return false;
    pid_t pid = fork();
    if (pid < 0)
    {
      ROS_ERROR_STREAM("[ DAIB-Supervisor ] fork failed for " << module.name
                       << ": " << std::strerror(errno));
      return false;
    }
    if (pid == 0)
    {
      if (setsid() < 0) _exit(126);
      std::vector<char *> argv;
      argv.reserve(module.command.size() + 1);
      for (std::string &part : module.command)
        argv.push_back(const_cast<char *>(part.c_str()));
      argv.push_back(nullptr);
      execvp(argv.front(), argv.data());
      _exit(127);
    }
    module.pid = pid;
    module.ready_since = ros::WallTime();
    module.stable_since = ros::WallTime();
    ROS_WARN_STREAM("[ DAIB-Supervisor ] started " << module.name
                    << " pid=" << module.pid);
    return true;
  }

  void signalProcessGroup(ManagedModule &module, int signal)
  {
    if (module.pid <= 0) return;
    if (kill(-module.pid, signal) != 0 && errno != ESRCH)
      ROS_ERROR_STREAM("[ DAIB-Supervisor ] signal " << signal << " to "
                       << module.name << " failed: " << std::strerror(errno));
  }

  bool reap(ManagedModule &module)
  {
    if (module.pid <= 0) return true;
    int status = 0;
    const pid_t result = waitpid(module.pid, &status, WNOHANG);
    if (result == 0) return false;
    if (result < 0 && errno != ECHILD) return false;
    ROS_WARN_STREAM("[ DAIB-Supervisor ] process exited: " << module.name
                    << " pid=" << module.pid);
    module.pid = -1;
    return true;
  }

  double backoffForAttempt(int attempt) const
  {
    return std::min(max_backoff_s_,
                    initial_backoff_s_ *
                        std::pow(backoff_multiplier_, std::max(0, attempt)));
  }

  void publishAck(std::uint64_t decision_session, std::uint64_t command_id,
                  AckState state, std::uint64_t reason = FAULT_NONE)
  {
    DaibActionAck message;
    message.header.stamp = ros::Time::now();
    message.decision_session = decision_session;
    message.command_id = command_id;
    message.source = static_cast<std::uint8_t>(Source::SUPERVISOR);
    message.ack_state = static_cast<std::uint8_t>(state);
    message.reason_mask = reason;
    ack_pub_.publish(message);
  }

  void publishRecoveryEvent(Source affected, std::uint64_t reason)
  {
    DaibEvent message;
    message.header.stamp = ros::Time::now();
    message.source = static_cast<std::uint8_t>(Source::SUPERVISOR);
    message.event_type = DaibEvent::MODULE_RECOVERED;
    message.session = session_;
    message.sequence = ++event_sequence_;
    message.valid_for_s = 2.0F;
    message.generation = 0;
    message.affected_source = static_cast<std::uint8_t>(affected);
    message.reason_mask = reason;
    event_pub_.publish(message);
  }

  void finishRecovery(ManagedModule &module, AckState state,
                      std::uint64_t reason)
  {
    publishAck(active_decision_session_, active_command_id_, state, reason);
    last_decision_session_ = active_decision_session_;
    last_command_id_ = active_command_id_;
    last_terminal_state_ = state;
    last_terminal_reason_ = reason;
    if (state == AckState::SUCCEEDED)
      publishRecoveryEvent(module.source, FAULT_NONE);
    active_command_ = false;
    module.recovery_active = false;
  }

  void failAttempt(ManagedModule &module, const ros::WallTime &now)
  {
    ++module.restart_attempts;
    module.ready_since = ros::WallTime();
    if (module.restart_attempts >= max_restart_attempts_)
    {
      module.state = ProcessState::LOCKOUT;
      finishRecovery(module, AckState::FAILED,
                     MODULE_PROCESS_EXITED | RECOVERY_EXHAUSTED);
      return;
    }
    module.state = ProcessState::BACKOFF;
    module.deadline = now +
                      ros::WallDuration(backoffForAttempt(
                          module.restart_attempts));
  }

  void commandCallback(const DaibDecisionCommandConstPtr &message)
  {
    if (message->action != DaibDecisionCommand::ACTION_RECOVER_MODULE ||
        message->target_source !=
            static_cast<std::uint8_t>(Source::SUPERVISOR))
      return;

    const Source affected = static_cast<Source>(message->affected_source);
    if (message->decision_session == last_decision_session_ &&
        message->command_id == last_command_id_)
    {
      publishAck(message->decision_session, message->command_id,
                 last_terminal_state_, last_terminal_reason_);
      return;
    }
    if (active_command_)
    {
      if (message->decision_session == active_decision_session_ &&
          message->command_id == active_command_id_)
        publishAck(message->decision_session, message->command_id,
                   AckState::EXECUTING);
      else
        publishAck(message->decision_session, message->command_id,
                   AckState::REJECTED, ACTION_ACK_TIMEOUT);
      return;
    }
    if (!message->valid_until.isZero() &&
        ros::Time::now() > message->valid_until)
    {
      publishAck(message->decision_session, message->command_id,
                 AckState::REJECTED, ACTION_ACK_TIMEOUT);
      return;
    }
    const auto iter = modules_.find(affected);
    if (iter == modules_.end() || !iter->second.enabled ||
        !iter->second.restart_allowed ||
        iter->second.state == ProcessState::LOCKOUT)
    {
      publishAck(message->decision_session, message->command_id,
                 AckState::REJECTED, RECOVERY_EXHAUSTED);
      return;
    }

    ManagedModule &module = iter->second;
    active_command_ = true;
    active_decision_session_ = message->decision_session;
    active_command_id_ = message->command_id;
    module.recovery_active = true;
    module.restart_attempts = 0;
    module.previous_session = latestSession(affected);
    publishAck(active_decision_session_, active_command_id_,
               AckState::ACCEPTED);
    publishAck(active_decision_session_, active_command_id_,
               AckState::EXECUTING);

    const ros::WallTime now = ros::WallTime::now();
    if (module.pid > 0)
    {
      signalProcessGroup(module, SIGINT);
      module.state = ProcessState::STOPPING_INT;
      module.deadline = now + ros::WallDuration(graceful_stop_s_);
    }
    else
    {
      module.state = ProcessState::BACKOFF;
      module.deadline = now + ros::WallDuration(initial_backoff_s_);
    }
  }

  void moduleStatusCallback(const DaibModuleStatusConstPtr &message)
  {
    const Source source = static_cast<Source>(message->source);
    if (source == Source::SUPERVISOR || source == Source::UNKNOWN) return;
    ObservedStatus &status = observed_status_[source];
    if (message->session < status.session ||
        (message->session == status.session &&
         !status.received.isZero() && message->sequence <= status.sequence))
      return;
    status.session = message->session;
    status.sequence = message->sequence;
    status.ready = message->ready;
    status.health = static_cast<HealthLevel>(message->health);
    status.received = ros::WallTime::now();
  }

  bool newSessionReady(ManagedModule &module, const ros::WallTime &now)
  {
    const auto iter = observed_status_.find(module.source);
    if (iter == observed_status_.end()) return false;
    const ObservedStatus &status = iter->second;
    const bool fresh = !status.received.isZero() &&
                       (now - status.received).toSec() <= 1.0;
    const bool ready = fresh && status.session > module.previous_session &&
                       status.ready && status.health != HealthLevel::FAULT;
    if (!ready)
    {
      module.ready_since = ros::WallTime();
      return false;
    }
    if (module.ready_since.isZero()) module.ready_since = now;
    return (now - module.ready_since).toSec() >= shadow_ready_s_;
  }

  void updateModule(ManagedModule &module, const ros::WallTime &now)
  {
    const bool exited = reap(module);
    if (exited && module.state == ProcessState::RUNNING)
    {
      module.state = ProcessState::STOPPED;
      module.stable_since = ros::WallTime();
      return;
    }

    switch (module.state)
    {
      case ProcessState::STOPPING_INT:
        if (module.pid <= 0)
        {
          module.state = ProcessState::BACKOFF;
          module.deadline = now + ros::WallDuration(
                                     backoffForAttempt(module.restart_attempts));
        }
        else if (now >= module.deadline)
        {
          signalProcessGroup(module, SIGTERM);
          module.state = ProcessState::STOPPING_TERM;
          module.deadline = now + ros::WallDuration(terminate_stop_s_);
        }
        break;
      case ProcessState::STOPPING_TERM:
        if (module.pid <= 0)
        {
          module.state = ProcessState::BACKOFF;
          module.deadline = now + ros::WallDuration(
                                     backoffForAttempt(module.restart_attempts));
        }
        else if (now >= module.deadline)
        {
          signalProcessGroup(module, SIGKILL);
          module.state = ProcessState::STOPPING_KILL;
        }
        break;
      case ProcessState::STOPPING_KILL:
        if (module.pid <= 0)
        {
          module.state = ProcessState::BACKOFF;
          module.deadline = now + ros::WallDuration(
                                     backoffForAttempt(module.restart_attempts));
        }
        break;
      case ProcessState::BACKOFF:
        if (now >= module.deadline)
        {
          module.previous_session = latestSession(module.source);
          if (spawn(module))
          {
            module.state = ProcessState::WAIT_READY;
            module.deadline = now +
                              ros::WallDuration(module.ready_timeout_s);
          }
          else
            failAttempt(module, now);
        }
        break;
      case ProcessState::WAIT_READY:
        if (module.pid <= 0)
          failAttempt(module, now);
        else if (newSessionReady(module, now))
        {
          module.state = ProcessState::RUNNING;
          module.stable_since = now;
          if (module.recovery_active)
            finishRecovery(module, AckState::SUCCEEDED, FAULT_NONE);
        }
        else if (now >= module.deadline)
        {
          signalProcessGroup(module, SIGINT);
          module.state = ProcessState::STOPPING_INT;
          module.deadline = now + ros::WallDuration(graceful_stop_s_);
          ++module.restart_attempts;
          if (module.restart_attempts >= max_restart_attempts_)
          {
            signalProcessGroup(module, SIGKILL);
            reap(module);
            module.state = ProcessState::LOCKOUT;
            if (module.recovery_active)
              finishRecovery(module, AckState::FAILED,
                             MODULE_PROCESS_EXITED | RECOVERY_EXHAUSTED);
          }
        }
        break;
      case ProcessState::RUNNING:
        if (!module.stable_since.isZero() &&
            (now - module.stable_since).toSec() >= stable_run_reset_s_)
          module.restart_attempts = 0;
        break;
      case ProcessState::STOPPED:
      case ProcessState::LOCKOUT:
        break;
    }
  }

  void timerCallback(const ros::WallTimerEvent &)
  {
    const ros::WallTime now = ros::WallTime::now();
    for (auto &entry : modules_) updateModule(entry.second, now);
  }

  void statusTimerCallback(const ros::WallTimerEvent &)
  {
    int running = 0;
    int lockouts = 0;
    for (const auto &entry : modules_)
    {
      if (entry.second.state == ProcessState::RUNNING) ++running;
      if (entry.second.state == ProcessState::LOCKOUT) ++lockouts;
    }
    DaibModuleStatus message;
    message.header.stamp = ros::Time::now();
    message.source = static_cast<std::uint8_t>(Source::SUPERVISOR);
    message.session = session_;
    message.sequence = ++status_sequence_;
    message.valid_for_s = static_cast<float>(2.0 / status_rate_hz_);
    message.health = lockouts == 0 ? DaibModuleStatus::HEALTH_NOMINAL
                                   : DaibModuleStatus::HEALTH_FAULT;
    message.fault_mask = lockouts == 0 ? FAULT_NONE : RECOVERY_EXHAUSTED;
    message.ready = true;
    message.generation = 0;
    message.trajectory_valid = false;
    message.consecutive_failures = static_cast<std::uint32_t>(lockouts);
    message.metric_primary = running;
    message.metric_secondary = lockouts;
    status_pub_.publish(message);
  }
};

}  // namespace daib_decision

int main(int argc, char **argv)
{
  ros::init(argc, argv, "daib_supervisor");
  daib_decision::SupervisorNode node;
  ros::spin();
  return 0;
}
