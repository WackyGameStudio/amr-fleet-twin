#include "amr_fleet_ros2/diagnostics_node.hpp"

#include <chrono>
#include <sstream>

namespace amr_fleet_ros2
{

namespace
{

diagnostic_msgs::msg::KeyValue MakeKV(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}

}  // namespace

FleetDiagnosticsNode::FleetDiagnosticsNode(const rclcpp::NodeOptions & options)
: Node("fleet_diagnostics_node", options),
  last_pose_rx_(0, 0, RCL_ROS_TIME)
{
  heartbeat_timeout_sec_ = declare_parameter<double>("heartbeat_timeout_sec", 3.0);
  const double publish_hz = declare_parameter<double>("publish_hz", 1.0);

  sub_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = sub_group_;

  poses_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
    "/fleet/poses",
    rclcpp::QoS(10),
    std::bind(&FleetDiagnosticsNode::OnPoses, this, std::placeholders::_1),
    sub_opts);

  kpi_sub_ = create_subscription<amr_fleet_interfaces::msg::FleetKpi>(
    "/fleet/kpi",
    rclcpp::QoS(10),
    std::bind(&FleetDiagnosticsNode::OnKpi, this, std::placeholders::_1),
    sub_opts);

  alarm_sub_ = create_subscription<std_msgs::msg::String>(
    "/fleet/alarms_json",
    rclcpp::QoS(20).reliable(),
    std::bind(&FleetDiagnosticsNode::OnAlarm, this, std::placeholders::_1),
    sub_opts);

  diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

  const auto period = std::chrono::duration<double>(publish_hz > 0.0 ? 1.0 / publish_hz : 1.0);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(period),
    std::bind(&FleetDiagnosticsNode::OnTimer, this),
    timer_group_);
}

void FleetDiagnosticsNode::OnPoses(const geometry_msgs::msg::PoseArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  has_poses_ = true;
  last_pose_rx_ = now();
  active_robots_ = msg->poses.size();
}

void FleetDiagnosticsNode::OnKpi(const amr_fleet_interfaces::msg::FleetKpi::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  has_kpi_ = true;
  last_kpi_ = *msg;
}

void FleetDiagnosticsNode::OnAlarm(const std_msgs::msg::String::SharedPtr msg)
{
  AlarmRecord rec;
  if (!ParseAlarmJson(msg->data, rec)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  ++alarm_count_;
  last_alarm_ = std::move(rec);
}

void FleetDiagnosticsNode::OnTimer()
{
  diag_pub_->publish(BuildDiagnosticArray(now()));
}

diagnostic_msgs::msg::DiagnosticArray FleetDiagnosticsNode::BuildDiagnosticArray(
  const rclcpp::Time & current_time)
{
  std::lock_guard<std::mutex> lock(mutex_);

  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = current_time;

  // 1. Telemetry heartbeat status
  diagnostic_msgs::msg::DiagnosticStatus hb;
  hb.name = "amr_fleet_twin/telemetry_heartbeat";
  hb.hardware_id = "amr_fleet_bridge";
  if (!has_poses_) {
    hb.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    hb.message = "Waiting for /fleet/poses telemetry";
  } else {
    const double age = (current_time - last_pose_rx_).seconds();
    if (age > heartbeat_timeout_sec_) {
      hb.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
      hb.message = "Telemetry heartbeat timed out";
    } else {
      hb.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      hb.message = "Telemetry stream active";
    }
    hb.values.push_back(MakeKV("age_sec", std::to_string(age)));
  }
  hb.values.push_back(MakeKV("active_robots", std::to_string(active_robots_)));
  arr.status.push_back(std::move(hb));

  // 2. Safety & traffic health status
  diagnostic_msgs::msg::DiagnosticStatus safety;
  safety.name = "amr_fleet_twin/fleet_safety_and_traffic";
  safety.hardware_id = "twin_fleet_sim";
  if (!has_kpi_ && alarm_count_ == 0) {
    safety.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    safety.message = "No KPI or alarm events recorded yet";
  } else if (last_alarm_.severity == "alarm" || last_kpi_.manual_interventions > 0) {
    safety.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    safety.message = last_alarm_.text.empty() ? "Manual intervention or alarm active" : last_alarm_.text;
  } else if (last_kpi_.deadlocks > 0 || last_kpi_.protective_stops > 0 || alarm_count_ > 0) {
    safety.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    safety.message = "Traffic deadlocks or protective stops observed";
  } else {
    safety.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    safety.message = "Fleet operating normally";
  }
  safety.values.push_back(MakeKV("completed_orders", std::to_string(last_kpi_.completed_orders)));
  safety.values.push_back(MakeKV("deadlocks", std::to_string(last_kpi_.deadlocks)));
  safety.values.push_back(MakeKV("protective_stops", std::to_string(last_kpi_.protective_stops)));
  safety.values.push_back(MakeKV("manual_interventions", std::to_string(last_kpi_.manual_interventions)));
  safety.values.push_back(MakeKV("alarm_count", std::to_string(alarm_count_)));
  if (!last_alarm_.kind.empty()) {
    safety.values.push_back(MakeKV("last_alarm_kind", last_alarm_.kind));
  }
  arr.status.push_back(std::move(safety));

  return arr;
}

}  // namespace amr_fleet_ros2
