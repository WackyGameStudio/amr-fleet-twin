from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    mqtt_host = LaunchConfiguration("mqtt_host")
    mqtt_port = LaunchConfiguration("mqtt_port")
    topic_prefix = LaunchConfiguration("topic_prefix")
    heartbeat_timeout = LaunchConfiguration("heartbeat_timeout_sec")

    return LaunchDescription([
        DeclareLaunchArgument("mqtt_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("mqtt_port", default_value="1883"),
        DeclareLaunchArgument("topic_prefix", default_value="amrtwin/v1"),
        DeclareLaunchArgument("heartbeat_timeout_sec", default_value="3.0"),
        Node(
            package="amr_fleet_ros2",
            executable="fleet_mqtt_bridge_node",
            name="fleet_mqtt_bridge_node",
            output="screen",
            parameters=[{
                "mqtt_host": mqtt_host,
                "mqtt_port": mqtt_port,
                "topic_prefix": topic_prefix,
            }],
        ),
        Node(
            package="amr_fleet_ros2",
            executable="fleet_diagnostics_node",
            name="fleet_diagnostics_node",
            output="screen",
            parameters=[{
                "heartbeat_timeout_sec": heartbeat_timeout,
                "publish_hz": 1.0,
            }],
        ),
    ])
