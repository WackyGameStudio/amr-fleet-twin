# AMR Fleet Twin

[![ci](https://github.com/WackyGameStudio/amr-fleet-twin/actions/workflows/ci.yml/badge.svg)](https://github.com/WackyGameStudio/amr-fleet-twin/actions/workflows/ci.yml)
[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

> UE5 pre-deployment validation testbed for AMR fleets — fleet sizing, bottleneck analysis, safety-throughput trade-off, external system integration over MQTT

[한국어](README.md) | English

A pre-deployment validation testbed in Unreal Engine 5.8 for **warehouse layouts, fleet sizing, traffic rules, safety settings, and external system integration** before deploying AMRs on site. The fleet control logic sits in a deterministic C++ layer separated from engine objects, so interactive viewport runs and headless batch experiments execute the same code and produce identical results.

![control panel, 8 robots, sim x8](docs/media/amr_panel.gif)

**Demo video (77 s)**: [docs/media/amr_fleet_twin_demo.mp4](docs/media/amr_fleet_twin_demo.mp4) — warehouse overview, control panel, traffic control off vs on, workers and safety fields, layout improvement (E2), 100-robot scale

## At a glance

| Question | Result | Details |
| :--- | :--- | :--- |
| How many robots fit? (E1) | Traffic control on: **peaks at 157.8 ± 4.1 orders/h with 8 robots**, then drops as deadlocks grow. Off: stalls near 78 orders/h while manual interventions surge | [E1](docs/experiments.md#e1-대수-산정-1차) |
| Where are the bottlenecks and what helps? (E2) | Bottlenecks are the bidirectional rack-aisle entries. Making aisles alternating one-way raises **throughput +21–44% at 12+ robots**, peak 157.8 → 189.5 orders/h, 0 deadlocks (−19% at 4 robots from longer detours) | [E2](docs/experiments.md#e2-병목과-레이아웃-개선) |
| What happens with mixed workers? (E3) | 3–6 workers → throughput −14–21%. Safety fields cut worker contacts by 55–75%; remaining contacts occur when a worker steps inside the stopping distance from the side | [E3](docs/experiments.md#e3-안전-필드--작업자-1차) |
| Does external WMS integration hold up? (Integration) | Mock WMS → MQTT → twin: **12/12 orders completed**, invalid orders rejected, 0 duplicates on retry, ACK round-trip **p50 4.0 ms** | [integration.md](docs/integration.md) |
| Does it scale? (P1) | At 100 robots · x8 sim speed, frame time stays 5.5–6.4 ms. Caching a UI bottleneck found with Unreal Insights cut **game thread time by 30–40%** | [performance.md](docs/performance.md) |
| Is it trustworthy? (Quality) | Same scenario & seed → identical KPIs and trajectory hashes. All 12 `w1_base` runs in E2 match E1 from 8 days earlier down to the trajectory hash. 33 UE Automation Tests, 39 pytest, CI | [Run](#run) |

| E1 Throughput by Fleet Size | E2 Node Wait Map (Bottlenecks) |
| :---: | :---: |
| ![E1](results/e1/20261119/throughput.png) | ![E2](results/e2/20261127/node_wait.png) |
| **E3 Worker Contacts by Safety Field** | **P1 Frame & Game Thread Time** |
| ![E3](results/e3/20261119/worker_contacts.png) | ![P1](docs/images/p1_frame_ms.png) |

## Architecture

```
Mock WMS (Python REST) ─ MQTT ─ Gateway ─ gRPC Relay ─┐
                                                      ▼
UE5 Twin: deterministic fleet layer (dispatch · reservation traffic control · deadlock recovery) + safety scanner/fields + worker NPCs + UMG control panel
          └ headless commandlet → Python experiment runner → manifest · KPI · plots
```

| Layout (`w1_base`, from one JSON) | UE Warehouse (same JSON) | Chase Camera: Workers & Safety Fields |
| :---: | :---: | :---: |
| ![layout](docs/images/layout_w1_base.png) | ![orbit](docs/images/b_orbit.jpg) | ![chase](docs/images/b_chase_workers.jpg) |

- **Layouts** (`python -m amr_fleet_twin.layout`): parametric generator → `layouts/*.json`. One-way outer ring, 4 rack aisles (single-lane), 4 stations, 3 charge docks, 2 parking spurs, speed zones, worker & restricted zones, worker paths. Validator checks rack clearance, strong connectivity, and "paths meet only at nodes, node spacing ≥ 1.2 m". `w1_loop` switches only the rack aisles to alternating one-way
- **UE**: `TwinWarehouseActor` builds the warehouse from the same JSON (instanced meshes); `TwinFleetSubsystem` ticks the fleet on a fixed 50 Hz clock
- **AMR**: differential-drive kinematic model (twin-core `TwinDiffDrive`) + path follower (stopping-distance speed profile, stop-and-turn-in-place for sharp turns) + A* (travel time + turn cost, one-way/speed/restricted rules)
- **Fleet control** (`FTwinFleetSim`, no engine objects, deterministic, [traffic_control.md](docs/traffic_control.md)): orders/tasks/macros, priority → FIFO greedy dispatch, node & corridor reservation traffic control, wait-for cycle deadlock detection → replan or yield to a free node, KPI JSON (including per-node wait time)
- **Safety** ([safety.md](docs/safety.md)): twin-core `TwinScan2D` (2D laser scanner, LaserScan layout) + speed-scaled protective/warning fields + turning field. State machine: slow → stop → auto-resume; stops over 30 s count as manual interventions. Worker NPCs walk 6 routes and do not yield to robots (worst-case assumption)
- **Experiments** ([experiments.md](docs/experiments.md)): scenario JSON + experiment spec (parameter matrix · seeds) → Python runner executes UE commandlets in parallel → manifest (input hashes · git state · engine version) · summary tables · plots · bottleneck heatmaps
- **Control UI** (UMG, built in C++ without widget assets): run controls, sim clock/speed, KPI tiles, robot table (click to chase), order queue, alert list. Alerts read from the fleet event log; replaying saved runs verifies that event logging does not alter simulation results
- **External integration** ([integration.md](docs/integration.md)): Mock WMS (REST) → MQTT → gateway → twin → ACK · progress · fleet status · alerts. Reliability via `order_id` deduplication + WMS retries
- **ROS 2 Jazzy bridge** ([ros2.md](docs/ros2.md)): Linux C++17 packages (`amr_fleet_interfaces`, `amr_fleet_ros2`) bridge the `amrtwin/v1` MQTT bus to `/tf`, `/amr_<id>/odom`, `/amr_<id>/scan` (opt-in `-AmrPublishScans`), `/fleet/kpi`, `/diagnostics`, and `/fleet/dispatch_order` service, verified in Ubuntu 24.04 ROS 2 CI ([ADRs](docs/adr.md))
- **Scale & performance** ([performance.md](docs/performance.md)): large warehouse `w2_large` (80 × 50 m), 25/50/100 robots × x1/x8. Unreal Insights analysis → `UInvalidationBox` caching on the control panel → Slate prepass/paint −87%

```
AmrFleetTwin.uproject
Source/AmrFleetTwin/   Project C++ (GameMode, control UI, frame recording, perf logging)
Plugins/TwinFleet/     Fleet core: layout, dispatch, traffic control, safety fields, workers, KPI, MQTT link
Plugins/TwinCore/      Shared plugin (git submodule: twin-core)
layouts/ robots/       Layout & robot specification JSONs
scenarios/ experiments/  Run conditions (scenarios) and experiment specs
results/               Experiment outputs (manifests, per-run scenarios & KPIs, summaries, plots)
python/                Layout generator, experiment runner/analysis, mock WMS (uv project)
docs/                  Design & experiment docs, images, demo media
```

Next up: mock PLC handshake, E2 follow-up (east-lane merge priority), safety fields scaled by worker approach speed, render thread optimization (instanced robot meshes).

## Getting Started

Requirements: Unreal Engine 5.8, Visual Studio 2022+ (C++ build), Git LFS, [uv](https://docs.astral.sh/uv/)

```bash
git lfs install
git clone --recurse-submodules https://github.com/WackyGameStudio/amr-fleet-twin.git
python Plugins/TwinCore/Scripts/sync_third_party.py   # prebuilt gRPC (first time, checks SHA-256)
cd python && uv sync
```

### Layouts

```bash
cd python
uv run python -m amr_fleet_twin.layout gen       # generate layouts/*.json presets
uv run python -m amr_fleet_twin.layout check     # validate rack clearance, connectivity, refs
uv run python -m amr_fleet_twin.layout preview   # docs/images/layout_<id>.png
```

### Run

Maps can be regenerated from a text script (lights only; warehouse geometry is spawned from JSON at runtime).

```bash
UnrealEditor-Cmd.exe <path>/AmrFleetTwin.uproject -run=pythonscript -script="<path>/Scripts/Editor/create_maps.py" -unattended -nullrhi
```

- Open `AmrFleetTwin.uproject` and press Play. Keys: `C` camera (top / chase / free), `=` `-` sim speed, `P` pause, `H` hide control panel. Panel buttons perform the same actions
- Flags: `-AmrScenario=scenarios/base_w1.json`, `-AmrLayout=w1_loop`, `-AmrRobots=8`, `-AmrWorkers=6`, `-AmrTraffic=off`, `-AmrSafety=fixed_large`, `-AmrSeed=2`, `-AmrTimeScale=4`, `-AmrChase=3`, `-AmrTextHUD` (legacy text overlay), `-AmrNoHUD`, `-AmrNoLink` (disable MQTT link)
- External-orders-only scenario: `-AmrScenario=scenarios/wms_w1.json` (no internal order generation, 4 robots)
- Visuals: per-robot colored paths (lines) and reserved nodes (rings), red ring when waiting on traffic, active safety fields while moving (yellow warning, red protective, bold on intrusion)
- Single headless run (KPI JSON): `UnrealEditor-Cmd.exe <path>/AmrFleetTwin.uproject -run=TwinFleetSim -Scenario=scenarios/base_w1.json -Robots=8 -Traffic=on -Out=Saved/Kpi/run.json -unattended -nullrhi`
- Batch experiments: `cd python && uv run python -m amr_fleet_twin.experiments run ../experiments/e1.json --ue-root <UE_ROOT>` ([experiments.md](docs/experiments.md))
- Headless screenshots: `UnrealEditor.exe <path>/AmrFleetTwin.uproject -game -RenderOffscreen -windowed -ForceRes -ResX=1920 -ResY=1080 -AmrShots=top,chase -AmrShotDelay=12` (with control UI: `-AmrShotUI`)
- Frame-sequence recording (demo video): add `-AmrRecord=10 -AmrRecordView=top|chase|orbit -AmrRecordWarmup=900 -AmrTimeScale=8`. Each frame advances the simulation by exactly `(1/30 s) × time scale`, keeping PNG sequences smooth regardless of render/save speed. Encode PNGs to mp4 with ffmpeg
- In PowerShell, quote arguments containing `.` such as `"-AmrScenario=scenarios/base_w1.json"` (otherwise PowerShell splits on `.json`)
- Tests: `UnrealEditor-Cmd.exe AmrFleetTwin.uproject -ExecCmds="Automation RunTests TwinCore+TwinFleet;Quit" -unattended -nullrhi` (33 tests), `cd python && uv run pytest` (32 tests) + `uv run pytest ../Plugins/TwinCore/python/tests` (7 tests). CI (GitHub Actions) checks the Python layer and layout generator consistency

### MQTT

UE does not connect to MQTT directly; it goes through a **gateway**.

```
UE (Twin Bridge Relay service, gRPC) ⇄ python -m twin_common.relay (paho) ⇄ MQTT broker ⇄ Mock WMS · Dashboard
```

- UE registers subscriptions and publishes via `FTwinRelayHub` (twin-core `TwinBridge`). Incoming messages are drained on the game thread via `Drain()`.
- The gateway mirrors UE's subscriptions onto the MQTT broker and forwards messages both ways, automatically reconnecting if either UE or the broker restarts.
- Measured: round-trip p50 0.7 ms (UE loopback), 0 lost/duplicate/reordered over 5,000 consecutive messages. The built-in UE `MQTT` plugin was rejected due to receive-path defects. Details: [docs/mqtt_spike.md](docs/mqtt_spike.md)
- Development broker is Python `amqtt`; Mosquitto or other brokers work as well.
- Fleet protocol (`amrtwin/v1`: orders, ACKs, status, fleet status, events, alerts, KPIs) and mock WMS usage: [docs/integration.md](docs/integration.md). One-line E2E test: `cd python && uv run python tools/link_e2e.py --ue-root <UE_ROOT>`

Gateway standalone probe (used to compare against the built-in UE MQTT plugin):

```bash
# 1) Broker + echo client
cd python && uv run python tools/mqtt_spike.py
# 2) Gateway
cd python && uv run python -m twin_common.relay --bridge 127.0.0.1:50051 --mqtt 127.0.0.1:1883 --name amr --status-topic amrtwin/v1/gateway/status
# 3) UE probe
UnrealEditor-Cmd.exe <path>/AmrFleetTwin.uproject -run=TwinMqttProbe -Echo -Out=<path>/mqtt_probe.json -unattended -nullrhi
```

## Scope & Limitations

- **Simulation only.** No real AMR or facility hardware integration is included; only interface boundaries (message schemas, ROS unit conventions) are defined. Facility (PLC) handshakes are not implemented yet.
- Numbers are relative comparisons under this simulation model. Robots use kinematics; workers walk fixed routes without yielding; contacts check geometric overlap only.
- Traffic control uses node and corridor reservations, requiring layouts to satisfy "paths meet only at nodes, node spacing ≥ 1.2 m" (verified by `layout check`).
- Battery/charging cycles and non-saturated demand patterns are not modeled.

## License

MIT ([LICENSE](LICENSE)). `Plugins/TwinCore` (twin-core) follows its own LICENSE and THIRD_PARTY_NOTICES.
