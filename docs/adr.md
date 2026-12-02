# Architecture Decision Records (AMR Fleet Twin)

## ADR-001: Engine-Decoupled Deterministic Fleet Simulation (`FTwinFleetSim`)
- **Context:** Running fleet sizing (E1) and layout experiments (E2/E3) directly through UE Actor ticks couples simulation trajectories to frame timing, rendering pauses, and `UObject` lifecycle.
- **Decision:** Implement the entire fleet simulation (`FTwinFleetSim`: layout graph, A* routing, task assignment, reservation traffic control, deadlock cycle detection, analytic 2D safety scan, KPI aggregation) in pure C++ with zero `UObject` dependencies, stepped at a fixed 50 Hz clock.
- **Consequences:** Interactive UE viewport play (`UTwinFleetSubsystem`) and headless batch runs (`TwinFleetSim` commandlet) execute identical code and produce identical trajectory hashes across runs (verified 12/12 between E1 and E2 `w1_base` 8 days apart).

## ADR-002: Reject UE `MQTTCore` Plugin in Favor of gRPC Relay Gateway
- **Context:** External WMS/FMS integration required reliable bi-directional MQTT communication.
- **Decision:** Evaluated UE 5.8's experimental `MQTTCore` plugin via a dedicated probe (`docs/mqtt_spike.md`) and documented 7 defects (2 crashes on retained/QoS≥1 and fragmented TCP reads, missing PUBACK, out-of-order TaskGraph delivery, UTF-8 byte-length bug). Replaced direct UE MQTT with an in-process gRPC `Relay` service (`TwinBridge`) connected to a Python `paho-mqtt` gateway (`twin_common.relay`).
- **Consequences:** Achieved 0.68 ms p50 RTT and 0/5,000 message loss in burst probes, plus clean process isolation if the broker or gateway restarts. Eliminated `repeated` fields in `relay.proto` to avoid cross-heap crashes between the prebuilt Protobuf 25.1 DLL and Unreal modules.

## ADR-003: Chunked Corridor Reservation & Wait-For Cycle Deadlock Resolution
- **Context:** Initial 2-lane right-hand traffic produced 1,224 deadlocks in 30 min (8 robots) due to small micro-loops.
- **Decision:** Enforce single-source layouts without un-noded crossings (`layout check`), use 2-node lookahead chunked reservations that lock bidirectional single-lane corridors as atomic units, and run per-step wait-for cycle detection with priority-based yield/replan/evacuation.
- **Consequences:** Raised peak 8-robot throughput from ~78 orders/h (traffic off, 381 interventions/h at 16 robots) to 157.8 orders/h, and alternating one-way aisles (`w1_loop`) raised 16-robot throughput +44% to 189.5 orders/h with 0 deadlocks.

## ADR-004: `UInvalidationBox` Caching for Slate Control Panel
- **Context:** 100-robot ×8 speed profiling (P1) showed frame averages of 4.58–6.37 ms, with Unreal Insights revealing Slate UI layout/paint (2.51 ms) as the #1 game-thread bottleneck—not simulation math.
- **Decision:** Wrap the pure-C++ UMG control panel (`AmrControlPanel.cpp`) in 4 `UInvalidationBox`es updating at 5 Hz.
- **Consequences:** Reduced `Slate::Prepass` by 87%, `Paint: Game UI` by 88%, and total Game Thread time by 30–40% (100×8: 5.37 → 3.76 ms).

## ADR-005: ROS 2 Jazzy Integration Boundary (`amr_fleet_ros2`)
- **Context:** Standardizing external fleet/robot observability for ROS 2 ecosystems (`tf2`, `LaserScan`, `Odometry`, `Diagnostics`, `ros2 bag`) without introducing DDS/ROS dependencies into the Windows UE5 build or perturbing simulation determinism.
- **Decision:** Keep the `amrtwin/v1` MQTT bus as the boundary. Add an opt-in `-AmrPublishScans` read-only telemetry flag in `FTwinFleetLink` (off by default) and implement a native Linux C++17 `rclcpp` package (`amr_fleet_ros2` + `amr_fleet_interfaces`) using `libmosquitto`, `tf2_ros`, `MultiThreadedExecutor`, and `diagnostic_msgs`.
- **Consequences:** Existing UE determinism and Windows builds remain untouched; Linux ROS 2 nodes build and test cleanly under `osrf/ros:jazzy-ros-base` CI and consume live UE telemetry across Windows ↔ WSL2.
