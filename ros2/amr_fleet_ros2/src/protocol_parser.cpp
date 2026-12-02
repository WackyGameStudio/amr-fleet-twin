#include "amr_fleet_ros2/protocol_parser.hpp"

#include <cmath>
#include <limits>

#include <nlohmann/json.hpp>

namespace amr_fleet_ros2
{

namespace
{

void SetYawQuaternion(double yaw, geometry_msgs::msg::Quaternion & q)
{
  const double half = 0.5 * yaw;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(half);
  q.w = std::cos(half);
}

std::string SafeNullableString(const nlohmann::json & obj, const char * key)
{
  if (!obj.contains(key) || obj[key].is_null()) {
    return "";
  }
  if (obj[key].is_string()) {
    return obj[key].get<std::string>();
  }
  return "";
}

}  // namespace

int ResolveRobotId(int explicit_id, const std::string & robot_name)
{
  if (explicit_id >= 0) {
    return explicit_id;
  }
  // Fallback for "AMR-01" -> 0, "AMR-02" -> 1, etc.
  const auto dash = robot_name.rfind('-');
  if (dash != std::string::npos && dash + 1 < robot_name.size()) {
    try {
      const int one_based = std::stoi(robot_name.substr(dash + 1));
      if (one_based >= 1) {
        return one_based - 1;
      }
    } catch (...) {
      return -1;
    }
  }
  return -1;
}

bool ParseFleetStateJson(
  const std::string & payload,
  const rclcpp::Time & stamp,
  std::vector<RobotOdomSample> & out_robots,
  geometry_msgs::msg::PoseArray & out_poses)
{
  out_robots.clear();
  out_poses.poses.clear();
  out_poses.header.stamp = stamp;
  out_poses.header.frame_id = "map";

  nlohmann::json root;
  try {
    root = nlohmann::json::parse(payload);
  } catch (...) {
    return false;
  }
  if (!root.is_object() || !root.contains("robots") || !root["robots"].is_array()) {
    return false;
  }

  for (size_t idx = 0; idx < root["robots"].size(); ++idx) {
    const auto & item = root["robots"][idx];
    if (!item.is_object()) {
      continue;
    }
    const int explicit_id = item.contains("id") && item["id"].is_number_integer()
      ? item["id"].get<int>()
      : -1;
    const std::string name = SafeNullableString(item, "name");
    int robot_id = ResolveRobotId(explicit_id, name);
    if (robot_id < 0) {
      robot_id = static_cast<int>(idx);
    }

    const double x = item.value("x", 0.0);
    const double y = item.value("y", 0.0);
    const double yaw = item.value("yaw", 0.0);
    const double speed = item.value("speed", 0.0);

    const std::string child_frame = "amr_" + std::to_string(robot_id) + "/base_link";

    RobotOdomSample sample;
    sample.robot_id = robot_id;
    sample.robot_name = name.empty() ? ("AMR-" + std::to_string(robot_id + 1)) : name;
    sample.child_frame_id = child_frame;

    sample.odom.header.stamp = stamp;
    sample.odom.header.frame_id = "map";
    sample.odom.child_frame_id = child_frame;
    sample.odom.pose.pose.position.x = x;
    sample.odom.pose.pose.position.y = y;
    sample.odom.pose.pose.position.z = 0.0;
    SetYawQuaternion(yaw, sample.odom.pose.pose.orientation);
    sample.odom.twist.twist.linear.x = speed;

    sample.tf.header.stamp = stamp;
    sample.tf.header.frame_id = "map";
    sample.tf.child_frame_id = child_frame;
    sample.tf.transform.translation.x = x;
    sample.tf.transform.translation.y = y;
    sample.tf.transform.translation.z = 0.0;
    sample.tf.transform.rotation = sample.odom.pose.pose.orientation;

    out_poses.poses.push_back(sample.odom.pose.pose);
    out_robots.push_back(std::move(sample));
  }
  return true;
}

bool ParseFleetScansJson(
  const std::string & payload,
  const rclcpp::Time & stamp,
  std::vector<ScanSample> & out_scans)
{
  out_scans.clear();
  nlohmann::json root;
  try {
    root = nlohmann::json::parse(payload);
  } catch (...) {
    return false;
  }
  if (!root.is_object() || !root.contains("scans") || !root["scans"].is_array()) {
    return false;
  }

  for (size_t idx = 0; idx < root["scans"].size(); ++idx) {
    const auto & item = root["scans"][idx];
    if (!item.is_object() || !item.contains("ranges") || !item["ranges"].is_array()) {
      continue;
    }
    const int explicit_id = item.contains("id") && item["id"].is_number_integer()
      ? item["id"].get<int>()
      : -1;
    const std::string name = SafeNullableString(item, "robot");
    int robot_id = ResolveRobotId(explicit_id, name);
    if (robot_id < 0) {
      robot_id = static_cast<int>(idx);
    }

    const std::string base_frame = "amr_" + std::to_string(robot_id) + "/base_link";
    const std::string frame_id = SafeNullableString(item, "frame_id");
    const std::string laser_frame = frame_id.empty()
      ? ("amr_" + std::to_string(robot_id) + "/laser_link")
      : frame_id;

    ScanSample sample;
    sample.robot_id = robot_id;
    sample.robot_name = name;
    sample.base_frame_id = base_frame;
    sample.laser_frame_id = laser_frame;

    sample.scan.header.stamp = stamp;
    sample.scan.header.frame_id = laser_frame;
    sample.scan.angle_min = item.value("angle_min", 0.0f);
    sample.scan.angle_max = item.value("angle_max", 0.0f);
    sample.scan.angle_increment = item.value("angle_increment", 0.0f);
    sample.scan.range_min = item.value("range_min", 0.05f);
    sample.scan.range_max = item.value("range_max", 8.0f);

    const auto & ranges = item["ranges"];
    sample.scan.ranges.reserve(ranges.size());
    for (const auto & r : ranges) {
      if (r.is_null()) {
        sample.scan.ranges.push_back(std::numeric_limits<float>::infinity());
      } else if (r.is_number()) {
        const float val = r.get<float>();
        sample.scan.ranges.push_back(val < 0.0f ? std::numeric_limits<float>::infinity() : val);
      } else {
        sample.scan.ranges.push_back(std::numeric_limits<float>::infinity());
      }
    }

    double mx = 0.3;
    double my = 0.0;
    double myaw = 0.0;
    if (item.contains("mount") && item["mount"].is_array() && item["mount"].size() >= 3) {
      mx = item["mount"][0].get<double>();
      my = item["mount"][1].get<double>();
      myaw = item["mount"][2].get<double>();
    }
    sample.mount_tf.header.stamp = stamp;
    sample.mount_tf.header.frame_id = base_frame;
    sample.mount_tf.child_frame_id = laser_frame;
    sample.mount_tf.transform.translation.x = mx;
    sample.mount_tf.transform.translation.y = my;
    sample.mount_tf.transform.translation.z = 0.15;
    SetYawQuaternion(myaw, sample.mount_tf.transform.rotation);

    out_scans.push_back(std::move(sample));
  }
  return true;
}

bool ParseFleetKpiJson(
  const std::string & payload,
  amr_fleet_interfaces::msg::FleetKpi & out_kpi)
{
  nlohmann::json root;
  try {
    root = nlohmann::json::parse(payload);
  } catch (...) {
    return false;
  }
  if (!root.is_object() || !root.contains("orders_done")) {
    return false;
  }
  out_kpi.sim_time = root.value("sim_time", 0.0);
  out_kpi.completed_orders = root.value("orders_done", 0);
  out_kpi.throughput_per_hour = root.value("throughput_per_hour", 0.0);
  out_kpi.deadlocks = root.value("deadlocks", 0);
  out_kpi.protective_stops = root.value("protective_stops", 0);
  out_kpi.manual_interventions = root.value("interventions", 0);
  return true;
}

bool ParseAlarmJson(
  const std::string & payload,
  AlarmRecord & out_alarm)
{
  nlohmann::json root;
  try {
    root = nlohmann::json::parse(payload);
  } catch (...) {
    return false;
  }
  if (!root.is_object() || !root.contains("kind")) {
    return false;
  }
  out_alarm.kind = SafeNullableString(root, "kind");
  out_alarm.severity = SafeNullableString(root, "severity");
  out_alarm.robot = SafeNullableString(root, "robot");
  out_alarm.order_id = SafeNullableString(root, "order_id");
  out_alarm.text = SafeNullableString(root, "text");
  out_alarm.sim_time = root.value("sim_time", 0.0);
  return true;
}

bool ParseOrderAckJson(
  const std::string & payload,
  OrderAck & out_ack)
{
  nlohmann::json root;
  try {
    root = nlohmann::json::parse(payload);
  } catch (...) {
    return false;
  }
  if (!root.is_object() || !root.contains("order_id") || !root.contains("result")) {
    return false;
  }
  out_ack.order_id = SafeNullableString(root, "order_id");
  const std::string result = SafeNullableString(root, "result");
  out_ack.accepted = (result == "accepted");
  out_ack.status = result;
  out_ack.reason = SafeNullableString(root, "reason");
  return !out_ack.order_id.empty();
}

std::string SerializeDispatchOrder(
  const amr_fleet_interfaces::srv::DispatchOrder::Request & req)
{
  nlohmann::json body;
  body["schema_version"] = 1;
  body["order_id"] = req.order_id;
  body["type"] = req.type.empty() ? "transport" : req.type;
  if (!req.from_node.empty()) {
    body["from"] = req.from_node;
  }
  body["to"] = req.to_node;
  body["priority"] = req.priority;
  if (!req.robot_id.empty()) {
    body["robot"] = req.robot_id;
  }
  return body.dump();
}

bool ParseCommandAckJson(
  const std::string & payload,
  CommandAck & out_ack)
{
  nlohmann::json root;
  try {
    root = nlohmann::json::parse(payload);
  } catch (...) {
    return false;
  }
  if (!root.is_object() || !root.contains("accepted")) {
    return false;
  }
  out_ack.request_id = SafeNullableString(root, "request_id");
  out_ack.accepted = root.value("accepted", false);
  out_ack.reason = SafeNullableString(root, "reason");
  return true;
}

std::string SerializeRobotCommand(
  const amr_fleet_interfaces::srv::RobotCommand::Request & req,
  const std::string & request_id)
{
  nlohmann::json body;
  body["schema_version"] = 1;
  if (!request_id.empty()) {
    body["request_id"] = request_id;
  }
  body["robot"] = req.robot_id;
  body["command"] = req.command;
  return body.dump();
}

std::string SerializeZoneControl(
  const amr_fleet_interfaces::srv::ZoneControl::Request & req,
  const std::string & request_id)
{
  nlohmann::json body;
  body["schema_version"] = 1;
  if (!request_id.empty()) {
    body["request_id"] = request_id;
  }
  body["zone_id"] = req.zone_id;
  body["kind"] = req.kind.empty() ? "maintenance" : req.kind;
  body["active"] = req.active;
  return body.dump();
}

}  // namespace amr_fleet_ros2
