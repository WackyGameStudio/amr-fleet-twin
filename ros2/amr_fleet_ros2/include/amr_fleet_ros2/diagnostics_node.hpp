#pragma once

#include <mutex>
#include <string>

#include "amr_fleet_interfaces/msg/fleet_kpi.hpp"
#include "amr_fleet_ros2/protocol_parser.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace amr_fleet_ros2
{

class FleetDiagnosticsNode : public rclcpp::Node
{
public:
  explicit FleetDiagnosticsNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  diagnostic_msgs::msg::DiagnosticArray BuildDiagnosticArray(const rclcpp::Time & now);

private:
  void OnPoses(const geometry_msgs::msg::PoseArray::SharedPtr msg);
  void OnKpi(const amr_fleet_interfaces::msg::FleetKpi::SharedPtr msg);
  void OnAlarm(const std_msgs::msg::String::SharedPtr msg);
  void OnTimer();

  double heartbeat_timeout_sec_ = 3.0;

  rclcpp::CallbackGroup::SharedPtr sub_group_;
  rclcpp::CallbackGroup::SharedPtr timer_group_;

  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr poses_sub_;
  rclcpp::Subscription<amr_fleet_interfaces::msg::FleetKpi>::SharedPtr kpi_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr alarm_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  bool has_poses_ = false;
  rclcpp::Time last_pose_rx_;
  size_t active_robots_ = 0;

  bool has_kpi_ = false;
  amr_fleet_interfaces::msg::FleetKpi last_kpi_;

  size_t alarm_count_ = 0;
  AlarmRecord last_alarm_;
};

}  // namespace amr_fleet_ros2
