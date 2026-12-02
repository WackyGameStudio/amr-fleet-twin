#include <chrono>
#include <memory>
#include <thread>

#include <gtest/gtest.h>

#include "amr_fleet_interfaces/msg/fleet_kpi.hpp"
#include "amr_fleet_ros2/diagnostics_node.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class DiagnosticsNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(DiagnosticsNodeTest, ReportsTelemetryAndSafetyTransitions)
{
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("heartbeat_timeout_sec", 0.35);
  opts.append_parameter_override("publish_hz", 20.0);

  auto diag_node = std::make_shared<amr_fleet_ros2::FleetDiagnosticsNode>(opts);
  auto helper = std::make_shared<rclcpp::Node>("test_helper");

  auto poses_pub = helper->create_publisher<geometry_msgs::msg::PoseArray>("/fleet/poses", 10);
  auto kpi_pub = helper->create_publisher<amr_fleet_interfaces::msg::FleetKpi>("/fleet/kpi", 10);
  auto alarm_pub = helper->create_publisher<std_msgs::msg::String>("/fleet/alarms_json", rclcpp::QoS(10).reliable());

  diagnostic_msgs::msg::DiagnosticArray latest;
  bool got_diag = false;
  auto sub = helper->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics",
    10,
    [&](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
      latest = *msg;
      got_diag = true;
    });

  // Initial state: waiting for telemetry -> WARN on heartbeat.
  const auto initial = diag_node->BuildDiagnosticArray(diag_node->now());
  ASSERT_EQ(initial.status.size(), 2u);
  EXPECT_EQ(initial.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::WARN);

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(diag_node);
  exec.add_node(helper);
  std::thread spinner([&]() { exec.spin(); });

  geometry_msgs::msg::PoseArray poses;
  poses.poses.resize(4);

  amr_fleet_interfaces::msg::FleetKpi kpi;
  kpi.completed_orders = 5;
  kpi.deadlocks = 1;
  kpi.protective_stops = 2;

  std_msgs::msg::String alarm;
  alarm.data = R"({"kind":"intervention","severity":"alarm","robot":"AMR-01","text":"stuck"})";

  // Keep publishing until both telemetry & alarm are observed in /diagnostics.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  bool observed_error = false;
  while (std::chrono::steady_clock::now() < deadline) {
    poses_pub->publish(poses);
    kpi_pub->publish(kpi);
    alarm_pub->publish(alarm);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto active = diag_node->BuildDiagnosticArray(diag_node->now());
    if (got_diag && active.status.size() == 2 &&
        active.status[0].level == diagnostic_msgs::msg::DiagnosticStatus::OK &&
        active.status[1].level == diagnostic_msgs::msg::DiagnosticStatus::ERROR)
    {
      observed_error = true;
      break;
    }
  }
  EXPECT_TRUE(observed_error);

  // Stop publishing and wait beyond heartbeat_timeout_sec (0.35 s) -> STALE.
  std::this_thread::sleep_for(std::chrono::milliseconds(450));
  const auto stale = diag_node->BuildDiagnosticArray(diag_node->now());
  EXPECT_EQ(stale.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::STALE);

  exec.cancel();
  spinner.join();
}
