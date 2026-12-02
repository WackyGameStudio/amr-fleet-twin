#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "amr_fleet_ros2/protocol_parser.hpp"
#include "nlohmann/json.hpp"

namespace
{
using amr_fleet_ros2::AlarmRecord;
using amr_fleet_ros2::CommandAck;
using amr_fleet_ros2::OrderAck;
using amr_fleet_ros2::ParseAlarmJson;
using amr_fleet_ros2::ParseCommandAckJson;
using amr_fleet_ros2::ParseFleetKpiJson;
using amr_fleet_ros2::ParseFleetScansJson;
using amr_fleet_ros2::ParseFleetStateJson;
using amr_fleet_ros2::ParseOrderAckJson;
using amr_fleet_ros2::ResolveRobotId;
using amr_fleet_ros2::RobotOdomSample;
using amr_fleet_ros2::ScanSample;
using amr_fleet_ros2::SerializeDispatchOrder;
using amr_fleet_ros2::SerializeRobotCommand;
using amr_fleet_ros2::SerializeZoneControl;
}  // namespace

TEST(ProtocolParserTest, ResolveRobotIdHandlesExplicitAndNamedIds)
{
  EXPECT_EQ(ResolveRobotId(2, "AMR-03"), 2);
  EXPECT_EQ(ResolveRobotId(-1, "AMR-01"), 0);
  EXPECT_EQ(ResolveRobotId(-1, "AMR-12"), 11);
  EXPECT_EQ(ResolveRobotId(-1, "unknown"), -1);
}

TEST(ProtocolParserTest, ParsesFleetStateWithYawQuaternionAndPoses)
{
  const std::string payload = R"({
    "schema_version": 1,
    "seq": 10,
    "sim_time": 4.5,
    "robots": [
      {"id": 0, "name": "AMR-01", "x": 1.25, "y": -2.5, "yaw": 1.57079632679, "speed": 0.85, "mode": "moving"},
      {"name": "AMR-02", "x": 3.0, "y": 4.0, "yaw": 0.0, "speed": 0.0, "mode": "idle"}
    ]
  })";

  std::vector<RobotOdomSample> robots;
  geometry_msgs::msg::PoseArray poses;
  const rclcpp::Time stamp(4, 500000000, RCL_ROS_TIME);

  ASSERT_TRUE(ParseFleetStateJson(payload, stamp, robots, poses));
  ASSERT_EQ(robots.size(), 2u);
  ASSERT_EQ(poses.poses.size(), 2u);
  EXPECT_EQ(poses.header.frame_id, "map");

  EXPECT_EQ(robots[0].robot_id, 0);
  EXPECT_EQ(robots[0].child_frame_id, "amr_0/base_link");
  EXPECT_NEAR(robots[0].odom.pose.pose.position.x, 1.25, 1e-6);
  EXPECT_NEAR(robots[0].odom.pose.pose.position.y, -2.5, 1e-6);
  EXPECT_NEAR(robots[0].odom.pose.pose.orientation.z, std::sin(M_PI / 4.0), 1e-6);
  EXPECT_NEAR(robots[0].odom.pose.pose.orientation.w, std::cos(M_PI / 4.0), 1e-6);
  EXPECT_NEAR(robots[0].odom.twist.twist.linear.x, 0.85, 1e-6);
  EXPECT_EQ(robots[0].tf.header.frame_id, "map");
  EXPECT_EQ(robots[0].tf.child_frame_id, "amr_0/base_link");

  EXPECT_EQ(robots[1].robot_id, 1);
  EXPECT_EQ(robots[1].child_frame_id, "amr_1/base_link");
}

TEST(ProtocolParserTest, RejectsMalformedFleetState)
{
  std::vector<RobotOdomSample> robots;
  geometry_msgs::msg::PoseArray poses;
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);

  EXPECT_FALSE(ParseFleetStateJson("not json", stamp, robots, poses));
  EXPECT_FALSE(ParseFleetStateJson(R"({"seq": 1})", stamp, robots, poses));
}

TEST(ProtocolParserTest, ParsesFleetScansAndMapsNullAndNegativeToInfinity)
{
  const std::string payload = R"({
    "schema_version": 1,
    "sim_time": 2.0,
    "scans": [{
      "id": 0,
      "robot": "AMR-01",
      "frame_id": "amr_0/laser_link",
      "mount": [0.3, 0.0, 0.0],
      "angle_min": -2.356,
      "angle_max": 2.356,
      "angle_increment": 0.01745,
      "range_min": 0.05,
      "range_max": 8.0,
      "ranges": [1.5, null, -1.0, 2.25]
    }]
  })";

  std::vector<ScanSample> scans;
  const rclcpp::Time stamp(2, 0, RCL_ROS_TIME);
  ASSERT_TRUE(ParseFleetScansJson(payload, stamp, scans));
  ASSERT_EQ(scans.size(), 1u);
  EXPECT_EQ(scans[0].scan.header.frame_id, "amr_0/laser_link");
  ASSERT_EQ(scans[0].scan.ranges.size(), 4u);
  EXPECT_FLOAT_EQ(scans[0].scan.ranges[0], 1.5f);
  EXPECT_TRUE(std::isinf(scans[0].scan.ranges[1]));
  EXPECT_TRUE(std::isinf(scans[0].scan.ranges[2]));
  EXPECT_FLOAT_EQ(scans[0].scan.ranges[3], 2.25f);
  EXPECT_EQ(scans[0].mount_tf.header.frame_id, "amr_0/base_link");
  EXPECT_EQ(scans[0].mount_tf.child_frame_id, "amr_0/laser_link");
  EXPECT_NEAR(scans[0].mount_tf.transform.translation.x, 0.3, 1e-6);
}

TEST(ProtocolParserTest, ParsesKpiPayload)
{
  const std::string payload = R"({
    "schema_version": 1,
    "sim_time": 120.5,
    "orders_done": 14,
    "throughput_per_hour": 157.8,
    "deadlocks": 2,
    "protective_stops": 3,
    "interventions": 1
  })";

  amr_fleet_interfaces::msg::FleetKpi kpi;
  ASSERT_TRUE(ParseFleetKpiJson(payload, kpi));
  EXPECT_DOUBLE_EQ(kpi.sim_time, 120.5);
  EXPECT_EQ(kpi.completed_orders, 14);
  EXPECT_DOUBLE_EQ(kpi.throughput_per_hour, 157.8);
  EXPECT_EQ(kpi.deadlocks, 2);
  EXPECT_EQ(kpi.protective_stops, 3);
  EXPECT_EQ(kpi.manual_interventions, 1);
  EXPECT_FALSE(ParseFleetKpiJson("{}", kpi));
}

TEST(ProtocolParserTest, ParsesAlarmAndAckAndSerializesOrder)
{
  AlarmRecord alarm;
  ASSERT_TRUE(ParseAlarmJson(
    R"({"sim_time": 12.0, "kind": "deadlock", "severity": "warning", "robot": "AMR-01", "order_id": null, "text": "cycle"})",
    alarm));
  EXPECT_EQ(alarm.kind, "deadlock");
  EXPECT_EQ(alarm.severity, "warning");
  EXPECT_EQ(alarm.robot, "AMR-01");
  EXPECT_TRUE(alarm.order_id.empty());

  OrderAck ack;
  ASSERT_TRUE(ParseOrderAckJson(
    R"({"order_id": "ros-1", "result": "accepted"})", ack));
  EXPECT_EQ(ack.order_id, "ros-1");
  EXPECT_TRUE(ack.accepted);
  EXPECT_EQ(ack.status, "accepted");

  ASSERT_TRUE(ParseOrderAckJson(
    R"({"order_id": "ros-2", "result": "rejected", "reason": "unknown node"})", ack));
  EXPECT_FALSE(ack.accepted);
  EXPECT_EQ(ack.reason, "unknown node");

  amr_fleet_interfaces::srv::DispatchOrder::Request req;
  req.order_id = "ros-9";
  req.type = "";
  req.from_node = "A1_3";
  req.to_node = "S1";
  req.priority = 3;
  req.robot_id = "AMR-02";
  const auto serialized = nlohmann::json::parse(SerializeDispatchOrder(req));
  EXPECT_EQ(serialized["schema_version"], 1);
  EXPECT_EQ(serialized["order_id"], "ros-9");
  EXPECT_EQ(serialized["type"], "transport");
  EXPECT_EQ(serialized["from"], "A1_3");
  EXPECT_EQ(serialized["to"], "S1");
  EXPECT_EQ(serialized["priority"], 3);
  EXPECT_EQ(serialized["robot"], "AMR-02");
}

TEST(ProtocolParserTest, SerializesRobotCommandAndZoneControlAndParsesCommandAck)
{
  amr_fleet_interfaces::srv::RobotCommand::Request rcmd;
  rcmd.robot_id = "AMR-03";
  rcmd.command = "pause";
  const auto rcmd_json = nlohmann::json::parse(SerializeRobotCommand(rcmd, "rcmd_7"));
  EXPECT_EQ(rcmd_json["request_id"], "rcmd_7");
  EXPECT_EQ(rcmd_json["robot"], "AMR-03");
  EXPECT_EQ(rcmd_json["command"], "pause");

  amr_fleet_interfaces::srv::ZoneControl::Request zreq;
  zreq.zone_id = "maint_north";
  zreq.kind = "maintenance";
  zreq.active = true;
  const auto zreq_json = nlohmann::json::parse(SerializeZoneControl(zreq, "zctrl_2"));
  EXPECT_EQ(zreq_json["request_id"], "zctrl_2");
  EXPECT_EQ(zreq_json["zone_id"], "maint_north");
  EXPECT_EQ(zreq_json["kind"], "maintenance");
  EXPECT_TRUE(zreq_json["active"].get<bool>());

  CommandAck cack;
  ASSERT_TRUE(ParseCommandAckJson(R"({"request_id": "rcmd_7", "accepted": true, "reason": ""})", cack));
  EXPECT_EQ(cack.request_id, "rcmd_7");
  EXPECT_TRUE(cack.accepted);
}
