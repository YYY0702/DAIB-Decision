#include <algorithm>
#include <cstdint>
#include <string>

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt64.h>

#include <daib_decision/DaibEvent.h>
#include <daib_decision/DaibModuleStatus.h>

#include "daib_decision/types.h"

namespace daib_decision
{

class LegacyStatusAdapter
{
public:
  LegacyStatusAdapter() : private_nh_("~")
  {
    private_nh_.param("publish_rate_hz", publish_rate_hz_, publish_rate_hz_);
    private_nh_.param("livo_timeout_s", livo_timeout_s_, livo_timeout_s_);
    private_nh_.param("explorer_timeout_s", explorer_timeout_s_,
                      explorer_timeout_s_);
    private_nh_.param("planner_input_timeout_s", planner_timeout_s_,
                      planner_timeout_s_);
    private_nh_.param("lio_busy_threshold_ms", lio_busy_threshold_ms_,
                      lio_busy_threshold_ms_);
    private_nh_.param("lio_overload_threshold_ms", lio_overload_threshold_ms_,
                      lio_overload_threshold_ms_);
    session_ = ros::WallTime::now().toNSec();

    odom_sub_ = nh_.subscribe("/daib_slam/odom", 5,
                              &LegacyStatusAdapter::odomCallback, this);
    slam_cloud_sub_ = nh_.subscribe("/daib_slam/planning_cloud", 1,
                                    &LegacyStatusAdapter::slamCloudCallback,
                                    this);
    degenerate_sub_ = nh_.subscribe("/daib_slam/degenerate", 1,
                                    &LegacyStatusAdapter::degenerateCallback,
                                    this);
    runtime_sub_ = nh_.subscribe("/daib_slam/lio_runtime_ms", 1,
                                 &LegacyStatusAdapter::runtimeCallback, this);
    explorer_ready_sub_ = nh_.subscribe(
        "/daib_explorer/ready", 1,
        &LegacyStatusAdapter::explorerReadyCallback, this);
    explorer_state_sub_ = nh_.subscribe(
        "/daib_explorer/state", 10,
        &LegacyStatusAdapter::explorerStateCallback, this);
    explorer_generation_sub_ = nh_.subscribe(
        "/daib_explorer/generation", 10,
        &LegacyStatusAdapter::explorerGenerationCallback, this);
    planner_cloud_sub_ = nh_.subscribe(
        "/daib_explorer/planning_cloud", 1,
        &LegacyStatusAdapter::plannerCloudCallback, this);
    accepted_generation_sub_ = nh_.subscribe(
        "/daib_ego/accepted_generation", 10,
        &LegacyStatusAdapter::acceptedGenerationCallback, this);
    bridge_state_sub_ = nh_.subscribe(
        "/daib_ego/bridge_state", 10,
        &LegacyStatusAdapter::bridgeStateCallback, this);

    status_pub_ = nh_.advertise<DaibModuleStatus>(
        "/daib_decision/module_status", 20, false);
    event_pub_ =
        nh_.advertise<DaibEvent>("/daib_decision/event", 20, false);
    timer_ = nh_.createWallTimer(ros::WallDuration(1.0 / publish_rate_hz_),
                                 &LegacyStatusAdapter::timerCallback, this);
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber odom_sub_, slam_cloud_sub_, degenerate_sub_, runtime_sub_;
  ros::Subscriber explorer_ready_sub_, explorer_state_sub_;
  ros::Subscriber explorer_generation_sub_, planner_cloud_sub_;
  ros::Subscriber accepted_generation_sub_, bridge_state_sub_;
  ros::Publisher status_pub_, event_pub_;
  ros::WallTimer timer_;

  std::uint64_t session_ = 0;
  std::uint64_t livo_sequence_ = 0;
  std::uint64_t explorer_sequence_ = 0;
  std::uint64_t planner_sequence_ = 0;
  std::uint64_t event_sequence_ = 0;
  double publish_rate_hz_ = 10.0;
  double livo_timeout_s_ = 1.0;
  double explorer_timeout_s_ = 2.5;
  double planner_timeout_s_ = 1.0;
  double lio_busy_threshold_ms_ = 25.0;
  double lio_overload_threshold_ms_ = 35.0;

  bool have_odom_ = false;
  bool have_slam_cloud_ = false;
  bool degenerate_ = true;
  double lio_runtime_ms_ = -1.0;
  bool explorer_ready_ = false;
  std::uint64_t explorer_generation_ = 0;
  bool have_planner_cloud_ = false;
  std::uint64_t accepted_generation_ = 0;
  std::string bridge_state_ = "WAIT_EXPLORER";
  ros::WallTime last_odom_, last_slam_cloud_, last_explorer_ready_;
  ros::WallTime last_planner_cloud_, last_bridge_state_;

  static bool fresh(const ros::WallTime &stamp, double timeout_s)
  {
    return !stamp.isZero() &&
           (ros::WallTime::now() - stamp).toSec() <= timeout_s;
  }

  void odomCallback(const nav_msgs::OdometryConstPtr &)
  {
    have_odom_ = true;
    last_odom_ = ros::WallTime::now();
  }
  void slamCloudCallback(const sensor_msgs::PointCloud2ConstPtr &)
  {
    have_slam_cloud_ = true;
    last_slam_cloud_ = ros::WallTime::now();
  }
  void degenerateCallback(const std_msgs::BoolConstPtr &message)
  {
    degenerate_ = message->data;
  }
  void runtimeCallback(const std_msgs::Float64ConstPtr &message)
  {
    lio_runtime_ms_ = message->data;
  }
  void explorerReadyCallback(const std_msgs::BoolConstPtr &message)
  {
    explorer_ready_ = message->data;
    last_explorer_ready_ = ros::WallTime::now();
  }
  void explorerGenerationCallback(const std_msgs::UInt64ConstPtr &message)
  {
    explorer_generation_ = message->data;
    if (explorer_generation_ > 0)
      publishEvent(EventType::GOAL_AVAILABLE, explorer_generation_);
  }
  void plannerCloudCallback(const sensor_msgs::PointCloud2ConstPtr &)
  {
    have_planner_cloud_ = true;
    last_planner_cloud_ = ros::WallTime::now();
  }
  void acceptedGenerationCallback(const std_msgs::UInt64ConstPtr &message)
  {
    accepted_generation_ = message->data;
  }
  void bridgeStateCallback(const std_msgs::StringConstPtr &message)
  {
    bridge_state_ = message->data;
    last_bridge_state_ = ros::WallTime::now();
  }

  void publishEvent(EventType type, std::uint64_t generation,
                    std::uint64_t reason_mask = FAULT_NONE)
  {
    DaibEvent message;
    message.header.stamp = ros::Time::now();
    message.source = static_cast<std::uint8_t>(Source::EXPLORER);
    message.event_type = static_cast<std::uint16_t>(type);
    message.session = session_;
    message.sequence = ++event_sequence_;
    message.valid_for_s = 5.0;
    message.generation = generation;
    message.reason_mask = reason_mask;
    event_pub_.publish(message);
  }

  void explorerStateCallback(const std_msgs::StringConstPtr &message)
  {
    const std::string &value = message->data;
    const bool has_new_goal = value.find("EXPLORE") != std::string::npos;
    if (!has_new_goal && value.find("goal_reached") != std::string::npos)
      publishEvent(EventType::GOAL_REACHED, explorer_generation_);
    if (!has_new_goal &&
        (value.find("goal_blocked") != std::string::npos ||
         value.find("new_obstacle") != std::string::npos))
      publishEvent(EventType::GOAL_BLOCKED, explorer_generation_);
    if (!has_new_goal && value.find("goal_stalled") != std::string::npos)
      publishEvent(EventType::GOAL_STALLED, explorer_generation_);
    if (!has_new_goal &&
        (value.find("no_safe_frontier") != std::string::npos ||
         value.find("WAIT_FOR_FRONTIER") != std::string::npos))
      publishEvent(EventType::NO_SAFE_FRONTIER, explorer_generation_,
                   NO_SAFE_FRONTIER);
    if (has_new_goal && explorer_generation_ > 0)
      publishEvent(EventType::GOAL_AVAILABLE, explorer_generation_);
  }

  void publishLivoStatus()
  {
    DaibModuleStatus message;
    message.header.stamp = ros::Time::now();
    message.source = static_cast<std::uint8_t>(Source::LIVO);
    message.session = session_;
    message.sequence = ++livo_sequence_;
    message.valid_for_s = livo_timeout_s_;
    const bool inputs_fresh = have_odom_ && have_slam_cloud_ &&
                              fresh(last_odom_, livo_timeout_s_) &&
                              fresh(last_slam_cloud_, livo_timeout_s_);
    message.ready = inputs_fresh;
    message.health = static_cast<std::uint8_t>(HealthLevel::NOMINAL);
    if (!inputs_fresh)
    {
      message.health = static_cast<std::uint8_t>(HealthLevel::FAULT);
      message.fault_mask |= ODOM_STALE;
    }
    else if (lio_runtime_ms_ >= lio_overload_threshold_ms_)
    {
      message.health =
          static_cast<std::uint8_t>(HealthLevel::RESOURCE_LIMITED);
      message.fault_mask |= LIO_OVERLOAD;
    }
    else if (degenerate_ || lio_runtime_ms_ >= lio_busy_threshold_ms_)
    {
      message.health = static_cast<std::uint8_t>(HealthLevel::DEGRADED);
      if (degenerate_) message.fault_mask |= GEOMETRY_DEGRADED;
    }
    message.metric_primary = lio_runtime_ms_;
    status_pub_.publish(message);
  }

  void publishExplorerStatus()
  {
    DaibModuleStatus message;
    message.header.stamp = ros::Time::now();
    message.source = static_cast<std::uint8_t>(Source::EXPLORER);
    message.session = session_;
    message.sequence = ++explorer_sequence_;
    message.valid_for_s = explorer_timeout_s_;
    message.ready = explorer_ready_ &&
                    fresh(last_explorer_ready_, explorer_timeout_s_);
    message.health = static_cast<std::uint8_t>(
        message.ready ? HealthLevel::NOMINAL : HealthLevel::FAULT);
    if (!message.ready) message.fault_mask = EXPLORER_STALE;
    message.generation = explorer_generation_;
    status_pub_.publish(message);
  }

  void publishPlannerStatus()
  {
    DaibModuleStatus message;
    message.header.stamp = ros::Time::now();
    message.source = static_cast<std::uint8_t>(Source::PLANNER);
    message.session = session_;
    message.sequence = ++planner_sequence_;
    message.valid_for_s = planner_timeout_s_;
    const bool cloud_fresh = have_planner_cloud_ &&
                             fresh(last_planner_cloud_, planner_timeout_s_);
    const bool odom_fresh = have_odom_ && fresh(last_odom_, planner_timeout_s_);
    // The legacy Bridge state topic is latched-on-change rather than a
    // heartbeat. Planner input readiness therefore comes from its live odom
    // and planning-cloud contracts; native Planner status will replace this.
    message.ready = cloud_fresh && odom_fresh;
    message.health = static_cast<std::uint8_t>(
        message.ready ? HealthLevel::NOMINAL : HealthLevel::FAULT);
    if (!cloud_fresh) message.fault_mask |= PLANNING_CLOUD_STALE;
    if (!odom_fresh) message.fault_mask |= ODOM_STALE;
    message.generation = accepted_generation_;
    message.trajectory_valid = false;
    status_pub_.publish(message);
  }

  void timerCallback(const ros::WallTimerEvent &)
  {
    publishLivoStatus();
    publishExplorerStatus();
    publishPlannerStatus();
  }
};

}  // namespace daib_decision

int main(int argc, char **argv)
{
  ros::init(argc, argv, "daib_legacy_status_adapter");
  daib_decision::LegacyStatusAdapter node;
  ros::spin();
  return 0;
}
