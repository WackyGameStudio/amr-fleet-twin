#pragma once

#include <string>
#include <vector>

#include "amr_fleet_interfaces/msg/fleet_kpi.hpp"
#include "amr_fleet_interfaces/srv/dispatch_order.hpp"
#include "amr_fleet_interfaces/srv/robot_command.hpp"
#include "amr_fleet_interfaces/srv/zone_control.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace amr_fleet_ros2
{

struct RobotOdomSample
{
  int robot_id = -1;
  std::string robot_name;
  std::string child_frame_id;
  nav_msgs::msg::Odometry odom;
  geometry_msgs::msg::TransformStamped tf;
};

struct ScanSample
{
  int robot_id = -1;
  std::string robot_name;
  std::string base_frame_id;
  std::string laser_frame_id;
  sensor_msgs::msg::LaserScan scan;
  geometry_msgs::msg::TransformStamped mount_tf;
};

struct AlarmRecord
{
  std::string kind;
  std::string severity;
  std::string robot;
  std::string order_id;
  std::string text;
  double sim_time = 0.0;
};

struct OrderAck
{
  std::string order_id;
  bool accepted = false;
  std::string status;
  std::string reason;
};

struct CommandAck
{
  std::string request_id;
  bool accepted = false;
  std::string reason;
};

/** Extract zero-based robot id from explicit id or "AMR-01" style name. Returns -1 if unparseable. */
int ResolveRobotId(int explicit_id, const std::string & robot_name);

/** Parse amrtwin/v1/fleet/state JSON into per-robot Odometry, TF, and fleet PoseArray. */
bool ParseFleetStateJson(
  const std::string & payload,
  const rclcpp::Time & stamp,
  std::vector<RobotOdomSample> & out_robots,
  geometry_msgs::msg::PoseArray & out_poses);

/** Parse amrtwin/v1/fleet/scans JSON into ROS LaserScan and base_link->laser_link static TF samples. */
bool ParseFleetScansJson(
  const std::string & payload,
  const rclcpp::Time & stamp,
  std::vector<ScanSample> & out_scans);

/** Parse amrtwin/v1/fleet/kpi JSON into FleetKpi message. */
bool ParseFleetKpiJson(
  const std::string & payload,
  amr_fleet_interfaces::msg::FleetKpi & out_kpi);

/** Parse amrtwin/v1/alarms or fleet/events JSON into AlarmRecord. */
bool ParseAlarmJson(
  const std::string & payload,
  AlarmRecord & out_alarm);

/** Parse amrtwin/v1/orders/<id>/ack JSON into OrderAck. */
bool ParseOrderAckJson(
  const std::string & payload,
  OrderAck & out_ack);

/** Serialize a DispatchOrder service request into amrtwin/v1/orders/submit JSON. */
std::string SerializeDispatchOrder(
  const amr_fleet_interfaces::srv::DispatchOrder::Request & req);

/** Parse amrtwin/v1/robot/command/ack or zone/control/ack JSON into CommandAck. */
bool ParseCommandAckJson(
  const std::string & payload,
  CommandAck & out_ack);

/** Serialize a RobotCommand service request into amrtwin/v1/robot/command JSON. */
std::string SerializeRobotCommand(
  const amr_fleet_interfaces::srv::RobotCommand::Request & req,
  const std::string & request_id = "");

/** Serialize a ZoneControl service request into amrtwin/v1/zone/control JSON. */
std::string SerializeZoneControl(
  const amr_fleet_interfaces::srv::ZoneControl::Request & req,
  const std::string & request_id = "");

}  // namespace amr_fleet_ros2
