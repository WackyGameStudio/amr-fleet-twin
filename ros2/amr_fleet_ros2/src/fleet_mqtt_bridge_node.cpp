#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <mosquitto.h>

#include "amr_fleet_interfaces/msg/fleet_kpi.hpp"
#include "amr_fleet_interfaces/srv/dispatch_order.hpp"
#include "amr_fleet_interfaces/srv/robot_command.hpp"
#include "amr_fleet_interfaces/srv/zone_control.hpp"
#include "amr_fleet_ros2/protocol_parser.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

namespace
{

class FleetMqttBridgeNode : public rclcpp::Node
{
public:
  FleetMqttBridgeNode()
  : Node("fleet_mqtt_bridge_node")
  {
    mqtt_host_ = declare_parameter<std::string>("mqtt_host", "127.0.0.1");
    mqtt_port_ = declare_parameter<int>("mqtt_port", 1883);
    topic_prefix_ = declare_parameter<std::string>("topic_prefix", "amrtwin/v1");
    ack_timeout_sec_ = declare_parameter<double>("ack_timeout_sec", 5.0);

    poses_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/fleet/poses", 10);
    kpi_pub_ = create_publisher<amr_fleet_interfaces::msg::FleetKpi>("/fleet/kpi", 10);
    alarms_pub_ = create_publisher<std_msgs::msg::String>("/fleet/alarms_json", rclcpp::QoS(20).reliable());

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    dispatch_srv_ = create_service<amr_fleet_interfaces::srv::DispatchOrder>(
      "/fleet/dispatch_order",
      std::bind(&FleetMqttBridgeNode::HandleDispatchOrder, this, std::placeholders::_1, std::placeholders::_2));
    robot_cmd_srv_ = create_service<amr_fleet_interfaces::srv::RobotCommand>(
      "/fleet/robot_command",
      std::bind(&FleetMqttBridgeNode::HandleRobotCommand, this, std::placeholders::_1, std::placeholders::_2));
    zone_ctrl_srv_ = create_service<amr_fleet_interfaces::srv::ZoneControl>(
      "/fleet/zone_control",
      std::bind(&FleetMqttBridgeNode::HandleZoneControl, this, std::placeholders::_1, std::placeholders::_2));

    mosquitto_lib_init();
    mosq_ = mosquitto_new("amr_fleet_ros2_bridge", true, this);
    if (!mosq_) {
      throw std::runtime_error("Failed to create mosquitto client");
    }
    mosquitto_connect_callback_set(mosq_, &FleetMqttBridgeNode::OnConnect);
    mosquitto_disconnect_callback_set(mosq_, &FleetMqttBridgeNode::OnDisconnect);
    mosquitto_message_callback_set(mosq_, &FleetMqttBridgeNode::OnMessage);
    mosquitto_reconnect_delay_set(mosq_, 1, 5, false);

    const int rc = mosquitto_connect_async(mosq_, mqtt_host_.c_str(), mqtt_port_, 30);
    if (rc != MOSQ_ERR_SUCCESS) {
      RCLCPP_WARN(get_logger(), "Initial MQTT connect_async to %s:%d returned %s",
        mqtt_host_.c_str(), mqtt_port_, mosquitto_strerror(rc));
    }
    mosquitto_loop_start(mosq_);
    RCLCPP_INFO(get_logger(), "AMR Fleet ROS 2 bridge listening on MQTT %s:%d (prefix=%s)",
      mqtt_host_.c_str(), mqtt_port_, topic_prefix_.c_str());
  }

  ~FleetMqttBridgeNode() override
  {
    if (mosq_) {
      mosquitto_disconnect(mosq_);
      mosquitto_loop_stop(mosq_, true);
      mosquitto_destroy(mosq_);
      mosq_ = nullptr;
    }
    mosquitto_lib_cleanup();
  }

private:
  static void OnConnect(struct mosquitto * mosq, void * userdata, int rc)
  {
    auto * self = static_cast<FleetMqttBridgeNode *>(userdata);
    if (rc != 0) {
      RCLCPP_WARN(self->get_logger(), "MQTT connect failed rc=%d", rc);
      return;
    }
    const std::string filter = self->topic_prefix_ + "/#";
    mosquitto_subscribe(mosq, nullptr, filter.c_str(), 1);
    RCLCPP_INFO(self->get_logger(), "Subscribed to %s", filter.c_str());
  }

  static void OnDisconnect(struct mosquitto *, void * userdata, int rc)
  {
    auto * self = static_cast<FleetMqttBridgeNode *>(userdata);
    if (rc != 0) {
      RCLCPP_WARN(self->get_logger(), "MQTT disconnected unexpectedly rc=%d", rc);
    }
  }

  static void OnMessage(struct mosquitto *, void * userdata, const struct mosquitto_message * msg)
  {
    if (!msg || !msg->topic || !msg->payload || msg->payloadlen <= 0) {
      return;
    }
    auto * self = static_cast<FleetMqttBridgeNode *>(userdata);
    const std::string topic(msg->topic);
    const std::string payload(static_cast<const char *>(msg->payload), static_cast<size_t>(msg->payloadlen));
    self->ProcessMqttMessage(topic, payload);
  }

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr GetOdomPublisher(int robot_id)
  {
    auto it = odom_pubs_.find(robot_id);
    if (it != odom_pubs_.end()) {
      return it->second;
    }
    const std::string topic = "/amr_" + std::to_string(robot_id) + "/odom";
    auto pub = create_publisher<nav_msgs::msg::Odometry>(topic, 10);
    odom_pubs_.emplace(robot_id, pub);
    return pub;
  }

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr GetScanPublisher(int robot_id)
  {
    auto it = scan_pubs_.find(robot_id);
    if (it != scan_pubs_.end()) {
      return it->second;
    }
    const std::string topic = "/amr_" + std::to_string(robot_id) + "/scan";
    auto pub = create_publisher<sensor_msgs::msg::LaserScan>(topic, rclcpp::SensorDataQoS());
    scan_pubs_.emplace(robot_id, pub);
    return pub;
  }

  void ProcessMqttMessage(const std::string & topic, const std::string & payload)
  {
    const rclcpp::Time stamp = now();
    if (topic == topic_prefix_ + "/fleet/state") {
      std::vector<amr_fleet_ros2::RobotOdomSample> robots;
      geometry_msgs::msg::PoseArray poses;
      if (!amr_fleet_ros2::ParseFleetStateJson(payload, stamp, robots, poses)) {
        return;
      }
      poses_pub_->publish(poses);
      std::vector<geometry_msgs::msg::TransformStamped> transforms;
      transforms.reserve(robots.size());
      {
        std::lock_guard<std::mutex> lock(pub_mutex_);
        for (const auto & sample : robots) {
          GetOdomPublisher(sample.robot_id)->publish(sample.odom);
          transforms.push_back(sample.tf);
        }
      }
      if (!transforms.empty()) {
        tf_broadcaster_->sendTransform(transforms);
      }
      return;
    }

    if (topic == topic_prefix_ + "/fleet/scans") {
      std::vector<amr_fleet_ros2::ScanSample> scans;
      if (!amr_fleet_ros2::ParseFleetScansJson(payload, stamp, scans)) {
        return;
      }
      std::vector<geometry_msgs::msg::TransformStamped> new_static_tfs;
      {
        std::lock_guard<std::mutex> lock(pub_mutex_);
        for (const auto & sample : scans) {
          GetScanPublisher(sample.robot_id)->publish(sample.scan);
          if (published_laser_tfs_.find(sample.robot_id) == published_laser_tfs_.end()) {
            published_laser_tfs_.emplace(sample.robot_id, true);
            new_static_tfs.push_back(sample.mount_tf);
          }
        }
      }
      if (!new_static_tfs.empty()) {
        static_tf_broadcaster_->sendTransform(new_static_tfs);
      }
      return;
    }

    if (topic == topic_prefix_ + "/fleet/kpi") {
      amr_fleet_interfaces::msg::FleetKpi kpi;
      if (amr_fleet_ros2::ParseFleetKpiJson(payload, kpi)) {
        kpi_pub_->publish(kpi);
      }
      return;
    }

    if (topic == topic_prefix_ + "/alarms") {
      std_msgs::msg::String msg;
      msg.data = payload;
      alarms_pub_->publish(msg);
      return;
    }

    const std::string orders_prefix = topic_prefix_ + "/orders/";
    if (topic.rfind(orders_prefix, 0) == 0 && topic.size() > 4 &&
        topic.compare(topic.size() - 4, 4, "/ack") == 0)
    {
      amr_fleet_ros2::OrderAck ack;
      if (amr_fleet_ros2::ParseOrderAckJson(payload, ack)) {
        std::lock_guard<std::mutex> lock(ack_mutex_);
        acks_[ack.order_id] = std::move(ack);
        ack_cv_.notify_all();
      }
      return;
    }

    if (topic == topic_prefix_ + "/robot/command/ack" || topic == topic_prefix_ + "/zone/control/ack") {
      amr_fleet_ros2::CommandAck ack;
      if (amr_fleet_ros2::ParseCommandAckJson(payload, ack) && !ack.request_id.empty()) {
        std::lock_guard<std::mutex> lock(ack_mutex_);
        cmd_acks_[ack.request_id] = std::move(ack);
        ack_cv_.notify_all();
      }
    }
  }

  void HandleDispatchOrder(
    const std::shared_ptr<amr_fleet_interfaces::srv::DispatchOrder::Request> req,
    std::shared_ptr<amr_fleet_interfaces::srv::DispatchOrder::Response> res)
  {
    if (req->order_id.empty()) {
      res->accepted = false;
      res->status = "rejected";
      res->reason = "order_id is required";
      return;
    }

    {
      std::lock_guard<std::mutex> lock(ack_mutex_);
      acks_.erase(req->order_id);
    }

    const std::string submit_topic = topic_prefix_ + "/orders/submit";
    const std::string body = amr_fleet_ros2::SerializeDispatchOrder(*req);
    const int rc = mosquitto_publish(
      mosq_, nullptr, submit_topic.c_str(), static_cast<int>(body.size()), body.data(), 1, false);
    if (rc != MOSQ_ERR_SUCCESS) {
      res->accepted = false;
      res->status = "error";
      res->reason = std::string("MQTT publish failed: ") + mosquitto_strerror(rc);
      return;
    }

    std::unique_lock<std::mutex> lock(ack_mutex_);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(ack_timeout_sec_);
    const bool got = ack_cv_.wait_until(lock, deadline, [&]() {
      return acks_.find(req->order_id) != acks_.end();
    });
    if (!got) {
      res->accepted = false;
      res->status = "timeout";
      res->reason = "Timed out waiting for twin order ack";
      return;
    }

    const auto & ack = acks_.at(req->order_id);
    res->accepted = ack.accepted;
    res->status = ack.status;
    res->reason = ack.reason;
  }

  template<typename ResponseT>
  void PublishCommandAndWaitAck(const std::string & topic, const std::string & request_id,
    const std::string & body, ResponseT & res)
  {
    {
      std::lock_guard<std::mutex> lock(ack_mutex_);
      cmd_acks_.erase(request_id);
    }
    const int rc = mosquitto_publish(
      mosq_, nullptr, topic.c_str(), static_cast<int>(body.size()), body.data(), 1, false);
    if (rc != MOSQ_ERR_SUCCESS) {
      res->accepted = false;
      res->reason = std::string("MQTT publish failed: ") + mosquitto_strerror(rc);
      return;
    }
    std::unique_lock<std::mutex> lock(ack_mutex_);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(ack_timeout_sec_);
    const bool got = ack_cv_.wait_until(lock, deadline, [&]() {
      return cmd_acks_.find(request_id) != cmd_acks_.end();
    });
    if (!got) {
      res->accepted = false;
      res->reason = "Timed out waiting for command ack";
      return;
    }
    const auto & ack = cmd_acks_.at(request_id);
    res->accepted = ack.accepted;
    res->reason = ack.reason;
  }

  void HandleRobotCommand(
    const std::shared_ptr<amr_fleet_interfaces::srv::RobotCommand::Request> req,
    std::shared_ptr<amr_fleet_interfaces::srv::RobotCommand::Response> res)
  {
    const std::string req_id = "rcmd_" + std::to_string(++cmd_seq_);
    PublishCommandAndWaitAck(topic_prefix_ + "/robot/command", req_id,
      amr_fleet_ros2::SerializeRobotCommand(*req, req_id), res);
  }

  void HandleZoneControl(
    const std::shared_ptr<amr_fleet_interfaces::srv::ZoneControl::Request> req,
    std::shared_ptr<amr_fleet_interfaces::srv::ZoneControl::Response> res)
  {
    const std::string req_id = "zctrl_" + std::to_string(++cmd_seq_);
    PublishCommandAndWaitAck(topic_prefix_ + "/zone/control", req_id,
      amr_fleet_ros2::SerializeZoneControl(*req, req_id), res);
  }

  std::string mqtt_host_;
  int mqtt_port_ = 1883;
  std::string topic_prefix_;
  double ack_timeout_sec_ = 5.0;
  int64_t cmd_seq_ = 0;

  struct mosquitto * mosq_ = nullptr;

  std::mutex pub_mutex_;
  std::unordered_map<int, rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr> odom_pubs_;
  std::unordered_map<int, rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr> scan_pubs_;
  std::unordered_map<int, bool> published_laser_tfs_;

  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr poses_pub_;
  rclcpp::Publisher<amr_fleet_interfaces::msg::FleetKpi>::SharedPtr kpi_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr alarms_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  rclcpp::Service<amr_fleet_interfaces::srv::DispatchOrder>::SharedPtr dispatch_srv_;
  rclcpp::Service<amr_fleet_interfaces::srv::RobotCommand>::SharedPtr robot_cmd_srv_;
  rclcpp::Service<amr_fleet_interfaces::srv::ZoneControl>::SharedPtr zone_ctrl_srv_;

  std::mutex ack_mutex_;
  std::condition_variable ack_cv_;
  std::map<std::string, amr_fleet_ros2::OrderAck> acks_;
  std::map<std::string, amr_fleet_ros2::CommandAck> cmd_acks_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FleetMqttBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
