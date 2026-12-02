# ROS 2 Jazzy Live E2E Verification Summary (`amr-fleet-twin` v1.1)

- **Date:** 2026-12-02
- **Environment:** Windows 11 (UE 5.8 `UnrealEditor.exe` `-game -nullrhi -AmrScenario=scenarios/wms_w1.json -AmrTimeScale=4 -AmrPublishScans` + `twin_common.relay`) ↔ WSL2 Ubuntu 24.04.4 LTS (`mosquitto 2.0.18`, ROS 2 Jazzy Jalisco `amr_fleet_ros2`)
- **Automated Tests:**
  - UE Automation Tests (`TwinCore+TwinFleet`): passed (`exit 0`, including new `AmrFleetTwin.TwinFleet.Link.OptionalScanTelemetry`)
  - Python `pytest`: 32 passed (`amr_fleet_twin`) + 7 passed (`twin_common`)
  - ROS 2 `colcon test`: 9 tests, 0 errors, 0 failures (`test_protocol_parser` 6/6, `test_diagnostics_node` 1/1, package checks)

## Live Service & Telemetry Verification

1. **Order Dispatch (`ros2 service call /fleet/dispatch_order`)**
   - Valid order (`order_id='ros-e2e-1'`, `from_node='A1_3'`, `to_node='S1'`, `robot_id='AMR-01'`):
     `accepted=True, status='accepted', reason=''`
   - Invalid node rejection (`order_id='ros-e2e-bad'`, `from_node='NO_SUCH_NODE'`):
     `accepted=False, status='rejected', reason="unknown node 'NO_SUCH_NODE' in 'from'"`
   - Order completion observed on `/fleet/kpi`: `sim_time: 94.0`, `completed_orders: 1`, `throughput_per_hour: 38.298`, `deadlocks: 0`
2. **Active Topics Observed (`ros2 topic list`)**
   - `/amr_0/odom`..`/amr_3/odom` (`nav_msgs/msg/Odometry`, `frame_id: map -> amr_0/base_link`)
   - `/amr_0/scan` (`sensor_msgs/msg/LaserScan`, `frame_id: amr_0/laser_link`, `angle_min: -2.356`, `angle_max: 2.356`, `range_max: 8.0`)
   - `/fleet/poses`, `/fleet/kpi`, `/fleet/alarms_json`, `/diagnostics`, `/tf`, `/tf_static`
3. **Diagnostics (`/diagnostics`)**
   - `amr_fleet_twin/telemetry_heartbeat`: level `OK` (`Telemetry stream active`, `active_robots: 4`, `age_sec: 0.006337`)
   - `amr_fleet_twin/fleet_safety_and_traffic`: level `OK` (`Fleet operating normally`)
4. **MCAP Bag Recording (`ros2 bag info /tmp/amr_e2e_bag_v3`)**
   - Duration: `5.495 s`, Size: `165.0 KiB`, Total Messages: `208`
   - `/amr_0/odom`: 45 | `/amr_0/scan`: 45 | `/fleet/poses`: 45 | `/tf`: 45 | `/fleet/kpi`: 23 | `/diagnostics`: 5
