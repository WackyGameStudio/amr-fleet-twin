# ROS 2 Jazzy Integration (`amr_fleet_ros2`)

`amr_fleet_interfaces` and `amr_fleet_ros2` expose the UE5 `FTwinFleetSim` testbed to standard ROS 2 Jazzy tooling (`tf2`, `nav_msgs`, `sensor_msgs`, `diagnostic_msgs`, `ros2 bag`, RViz2) without adding DDS/ROS build dependencies to Unreal Engine on Windows or perturbing deterministic simulation hashes.

## Architecture

```
UE5 Twin (FTwinFleetSim + FTwinFleetLink)
  └─ gRPC TwinBridge Relay ⇄ twin_common.relay ⇄ Mosquitto MQTT (amrtwin/v1/*)
                                                       │
                                                       ▼ (libmosquitto, C++17)
ROS 2 Jazzy (Ubuntu 24.04)
  ├─ fleet_mqtt_bridge_node
  │    ├─ Pub: /tf (map -> amr_<id>/base_link), /tf_static (base_link -> laser_link)
  │    ├─ Pub: /amr_<id>/odom (nav_msgs/Odometry), /amr_<id>/scan (sensor_msgs/LaserScan)
  │    ├─ Pub: /fleet/poses (PoseArray), /fleet/kpi (FleetKpi), /fleet/alarms_json
  │    └─ Srv: /fleet/dispatch_order (amr_fleet_interfaces/srv/DispatchOrder)
  └─ fleet_diagnostics_node (MultiThreadedExecutor)
       └─ Pub: /diagnostics (diagnostic_msgs/DiagnosticArray @ 1 Hz)
```

## Topic, Service & QoS Matrix

| Interface | Type | QoS | Notes |
| :--- | :--- | :--- | :--- |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Default / Transient Local | `map -> amr_<id>/base_link -> amr_<id>/laser_link` |
| `/amr_<id>/odom` | `nav_msgs/Odometry` | Reliable (10) | Planar ROS REP 103 pose & forward speed |
| `/amr_<id>/scan` | `sensor_msgs/LaserScan` | `SensorDataQoS` (Best Effort) | Opt-in via UE `-AmrPublishScans` (`bPublishScans = false` default) |
| `/fleet/poses` | `geometry_msgs/PoseArray` | Reliable (10) | All active robot poses in `map` |
| `/fleet/kpi` | `amr_fleet_interfaces/FleetKpi` | Reliable (10) | `sim_time`, `completed_orders`, `throughput_per_hour`, `deadlocks`, `protective_stops`, `manual_interventions` |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Reliable (10) | Heartbeat freshness (`OK`/`WARN`/`STALE`) & safety/traffic state |
| `/fleet/dispatch_order` | `amr_fleet_interfaces/srv/DispatchOrder` | Service | Validates & dispatches order to UE over `amrtwin/v1/orders/submit` and awaits ACK |
| `/fleet/robot_command` | `amr_fleet_interfaces/srv/RobotCommand` | Service | Sends `pause`/`resume`/`charge`/`cancel`/`fault`/`clear_fault` to `amrtwin/v1/robot/command` |
| `/fleet/zone_control` | `amr_fleet_interfaces/srv/ZoneControl` | Service | Toggles `maintenance`/`obstacle`/`jit` on `amrtwin/v1/zone/control` and awaits ACK |

### VDA 5050 v2.0 Topics (`FTwinFleetLink`)

When `FSettings::bEnableControlTopics = true` (enabled by default in `UTwinFleetSubsystem`), `FTwinFleetLink` additionally handles:
- `vda5050/v2/twinfleet/<serial>/instantActions` (`startPause`, `stopPause`, `cancelOrder`, `startCharging`, `clearFault`)
- `vda5050/v2/twinfleet/<serial>/order` (`orderId`, `nodes` -> transport/move dispatch)
- Emits VDA 5050 v2.0 `vda5050/v2/twinfleet/<serial>/state` acknowledgements alongside `amrtwin/v1/*` telemetry (`soc`, `carrying`, `capability`, `charging_s`, `starvation_s`).

## Build & Test (Ubuntu 24.04 / ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_amr_ws && cd ~/ros2_amr_ws
colcon build --base-paths /path/to/amr-fleet-twin/ros2 --packages-select amr_fleet_interfaces amr_fleet_ros2 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
colcon test --base-paths /path/to/amr-fleet-twin/ros2 --packages-select amr_fleet_interfaces amr_fleet_ros2 --event-handlers console_direct+
colcon test-result --verbose
```

## Live Launch (UE5 + Relay + ROS 2)

```bash
# 1. Start Mosquitto MQTT broker (port 1883)
# 2. Launch UE5 headless with external WMS scenario + scan telemetry:
UnrealEditor.exe AmrFleetTwin.uproject -game -nullrhi -nosound -unattended -AmrNoHUD -AmrScenario=scenarios/wms_w1.json -AmrTimeScale=4 -AmrPublishScans -TwinBridgePort=50061
# 3. Start gRPC-MQTT relay gateway:
cd python && uv run python -m twin_common.relay --bridge 127.0.0.1:50061 --mqtt 127.0.0.1:1883 --name amr
# 4. Launch ROS 2 nodes:
source ~/ros2_amr_ws/install/setup.bash
ros2 launch amr_fleet_ros2 fleet_twin.launch.py
```

![ROS 2 Jazzy Live E2E Telemetry](images/ros2_jazzy_e2e.png)

Latest live E2E verification summary is recorded in [results/ros2/e2e_summary.md](../results/ros2/e2e_summary.md).
