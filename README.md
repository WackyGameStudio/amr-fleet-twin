# AMR Fleet Twin

[![ci](https://github.com/WackyGameStudio/amr-fleet-twin/actions/workflows/ci.yml/badge.svg)](https://github.com/WackyGameStudio/amr-fleet-twin/actions/workflows/ci.yml)
[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

> UE5 pre-deployment validation testbed for AMR fleets — fleet sizing, bottleneck analysis, safety-throughput trade-off, external system integration over MQTT

한국어 | [English](README.en.md)

AMR을 현장에 투입하기 전에 **창고 레이아웃·로봇 대수·교통 규칙·안전 설정·외부 시스템 연동**을 Unreal Engine 5.8 시뮬레이션에서 정량 검증하는 테스트베드입니다. 관제 로직은 엔진 객체와 분리된 결정론 C++ 계층이라, 화면 실행과 헤드리스 배치 실험이 같은 코드로 같은 결과를 냅니다.

![control panel, v2.0 factory + warehouse dashboard](docs/media/factory_warehouse_v2.gif)

**v2.0 쇼케이스 (14 s)**: [docs/media/amr_fleet_twin_v2_demo.mp4](docs/media/amr_fleet_twin_v2_demo.mp4) · **v1.0 풀 데모 (77 s)**: [docs/media/amr_fleet_twin_demo.mp4](docs/media/amr_fleet_twin_demo.mp4)

## 한눈에

| 질문 | 결과 | 상세 |
| :--- | :--- | :--- |
| 몇 대가 적당한가 (E1) | 교통 제어 on: **8대에서 157.8 ± 4.1 주문/h로 최대**, 그 이상은 교착이 늘어 감소. off: 약 78 주문/h에서 정체, 수동 개입 급증 | [E1](docs/experiments.md#e1-대수-산정-1차) |
| 어디가 막히고, 고치면 얼마나 나아지나 (E2) | 병목은 양방향 랙 통로 입구. 통로를 교대 일방통행으로 바꾸면 **12대 이상에서 처리량 +21~44%**, 정점 157.8 → 189.5 주문/h, 교착 0 | [E2](docs/experiments.md#e2-병목과-레이아웃-개선) |
| 사람이 섞이면 (E3) | 작업자 3~6명 → 처리량 −14~21%. 안전 필드가 작업자 접촉을 55~75% 줄임 | [E3](docs/experiments.md#e3-안전-필드--작업자-1차) |
| **AGV vs Hybrid AMR (v2.0, E4)** | 복합 **공장+물류창고(`80 × 50 m`)** 에서 ORCA 양보·스무스 코너·동적 재경로(`amr`)가 `rail` 대비 **처리량 2.36~2.62×(66.7→174.8, 62.2→146.7 주문/h)**, **교착 −74~79%**, **교통 대기 −56~60%** | [E4](docs/experiments.md#e4-agv-vs-hybrid-amr-공장창고-복합) |
| **FMS·배터리 정책 트레이드오프 (v2.0, E5)** | SmartFMS + 기회 충전(`opportunity`)은 `critical` 대비 **저전력 긴급 경보 50% 감소(10.0→5.0)**·**교착 −33%(15.3→10.3)**, 피크 처리량은 조기 충전 분(약 14%)과 트레이드오프 | [E5](docs/experiments.md#e5-fms-배차--배터리-관리-정책) |
| 상위 시스템·ROS 2 연동 | 모의 WMS + MQTT + **VDA 5050 v2.0**(`instantActions`/`order`/`state`) + ROS 2 Jazzy(`DispatchOrder`, **`RobotCommand`**, **`ZoneControl`** 서비스) | [integration.md](docs/integration.md), [ros2.md](docs/ros2.md) |
| 규모·품질 (P1 / CI) | 100대·x8 배속 `UInvalidationBox` 캐싱으로 게임 스레드 **−30~40%**. UE Automation **43/43**, Python `pytest` **34/34**, ROS 2 `colcon test` **10/10** | [performance.md](docs/performance.md), [실행](#실행) |

| AGV (`rail`) vs Hybrid AMR (`ORCA` + 동적 재경로) | 복합 공장+물류창고 v2.0 3D 전경 |
| :---: | :---: |
| ![AGV vs AMR](docs/media/agv_vs_amr_avoidance.gif) | ![Factory Overview](docs/images/f1_factory_overview.jpg) |
| **E4 AGV vs Hybrid AMR 비교** | **E5 FMS 배차 · 기회 충전 비교** |
| ![E4](docs/images/e4_agv_vs_amr.png) | ![E5](docs/images/e5_fms_policy.png) |
| **실시간 ORCA 플라자 회피 (동적 적재물 + 교행)** | **Command & Control 대시보드 v2.0** |
| ![Plaza Avoidance](docs/images/f1_plaza_avoidance.jpg) | ![Control Panel v2](docs/images/f1_control_panel_v2.jpg) |

## 구조

```
모의 WMS (Python REST) ─ MQTT ─ 게이트웨이 ─ gRPC Relay ─┐
                                                          ▼
UE5 트윈: 결정론 관제 계층(할당·예약 교통 제어·교착 해소) + 안전 스캐너·필드 + 작업자 NPC + UMG 관제 UI
          └ 헤드리스 커맨드릿 → Python 실험 러너 → 매니페스트·KPI·그래프
```

| 레이아웃 (`w1_base`, JSON 하나에서 생성) | UE 창고 (같은 JSON) | 추적 카메라: 작업자와 안전 필드 |
| :---: | :---: | :---: |
| ![layout](docs/images/layout_w1_base.png) | ![orbit](docs/images/b_orbit.jpg) | ![chase](docs/images/b_chase_workers.jpg) |

- **레이아웃** (`python -m amr_fleet_twin.layout`): 파라메트릭 생성기 → `layouts/*.json`. 창고 `w1_base`/`w1_loop`/`w2_large` 및 **복합 공장+창고 `f1_factory_warehouse`(`80 × 50 m`)**(단일/광폭 통로, 중앙 자유 공간 플라자, 자동 충전 베이, 자동문 2, CNC/ASM/QC/PACK 생산 셀 6, 동적 임시 적재물)
- **UE**: `TwinWarehouseActor`가 같은 JSON으로 창고·기계·충전기·구역 패드를 생성하고, `TwinFleetSubsystem`이 고정 스텝(50 Hz) 시계로 플릿과 적재 화물·배터리 LED·오버레이를 갱신
- **AMR (v2.0 Hybrid Navigation)**: 차동 구동(twin-core `TwinDiffDrive`) + 곡률 기반 스무스 코너 프로파일링 + 자유 공간·광폭 구간 2D ORCA/VO 상호 회피(`FTwinLocalAvoidance`) + 정체·임시 적재물·유지보수 구역 동적 A* 재경로(`TryDynamicReroute`) + Nav2형 후진 복구(`BackUpLeft`)
- **관제 / ACS (v2.0, [traffic_control.md](docs/traffic_control.md))**: 이기종 플릿(`amr_tote` + `amr_pallet`), **SmartFMS**(ETA + 혼잡도 + SoC + 에이징 + capability), 기회/임계 충전·자동 충전 도킹, CNC/ASM/QC/PACK 버퍼·`LineStarvation` 경보, 자동문 인터록(`DOOR_N/S`), 실시간 오퍼레이터 제어
- **안전** ([safety.md](docs/safety.md)): twin-core `TwinScan2D`(2D 레이저 스캐너, LaserScan 형식) + 속도 연동 보호·경고 필드 + 회전 필드. 감속 → 정지 → 자동 재출발, 30 s 넘게 정지하면 수동 개입으로 집계. 작업자 NPC는 경로 6개를 걷고 로봇에게 양보하지 않음(최악 가정)
- **실험** ([experiments.md](docs/experiments.md)): 시나리오 JSON + 실험 스펙(파라미터 행렬·시드) → Python 러너가 UE 커맨드릿을 병렬 실행 → 매니페스트(입력 해시·git 상태·엔진 버전)·요약 표·그래프·병목 지도
- **관제 UI (Command & Control Dashboard v2.0)**: UMG built in C++(`UInvalidationBox` 캐싱). 오버레이 토글(`HEAT`/`AVOID`/`ZONE`/`SAFE`), 14종 KPI(처리량·SoC·라인 결품·ORCA 회피/재경로), 6개 셀 버퍼 스트립, 로봇 선택 제어 바(`Follow/Pause/Charge/Cancel/Fault`), 원클릭 데모 트리거(`+JIT Order`/`Pallet Blk`/`Maint Zone`)
- **외부 연동 & VDA 5050 v2.0 / ROS 2 Jazzy** ([integration.md](docs/integration.md), [ros2.md](docs/ros2.md)): `amrtwin/v1/*` 외에 `robot/command`, `zone/control`, `vda5050/v2/twinfleet/+/{instantActions,order,state}` 지원. ROS 2 `amr_fleet_ros2`는 `/tf`, `/amr_<id>/odom`, `/amr_<id>/scan`, `/fleet/kpi`, `/diagnostics` 및 `/fleet/dispatch_order`, `/fleet/robot_command`, `/fleet/zone_control` 서비스 제공
- **규모·성능** ([performance.md](docs/performance.md)): 대형 창고 `w2_large`(80 × 50 m), 25/50/100대 × x1/x8. Insights 분석 → 관제 패널 `UInvalidationBox` 캐싱 → Slate 프리패스·페인트 −87%

| ROS 2 Jazzy 라이브 E2E 텔레메트리 (`/amr_<id>/odom` + `/amr_0/scan` + `/diagnostics`) |
| :---: |
| ![ROS 2 Jazzy Live E2E](docs/images/ros2_jazzy_e2e.png) |

```
AmrFleetTwin.uproject
Source/AmrFleetTwin/   프로젝트 전용 C++ (GameMode, 관제 UI, 녹화·성능 기록)
Plugins/TwinFleet/     관제: 레이아웃, 작업 할당, 교통 제어, 안전 필드, 작업자, KPI, MQTT 링크
Plugins/TwinCore/      공통 플러그인 (git submodule: twin-core)
layouts/ robots/       레이아웃·로봇 사양 JSON
scenarios/ experiments/  실행 조건(시나리오)과 실험 스펙
results/               실험 결과 (매니페스트, 실행별 시나리오·KPI, 요약, 그림)
python/                레이아웃 생성, 실험 러너·분석, 모의 WMS (uv 프로젝트)
docs/                  설계·실험 문서, 이미지·영상
```

다음 단계: 모의 PLC 핸드셰이크, E2 후속(동쪽 레인 합류점 우선순위), 사람 접근 속도를 반영한 안전 필드, 렌더 스레드(로봇 ISM화).

## 시작하기

요구 사항: Unreal Engine 5.8, Visual Studio 2022 이상 (C++ 빌드), Git LFS, [uv](https://docs.astral.sh/uv/)

```bash
git lfs install
git clone --recurse-submodules https://github.com/WackyGameStudio/amr-fleet-twin.git
python Plugins/TwinCore/Scripts/sync_third_party.py   # gRPC 사전 빌드 (처음 한 번, SHA-256 확인)
cd python && uv sync
```

### 레이아웃

```bash
cd python
uv run python -m amr_fleet_twin.layout gen       # layouts/*.json 생성 (프리셋)
uv run python -m amr_fleet_twin.layout check     # 검증: 랙 간섭, 강연결성, 참조
uv run python -m amr_fleet_twin.layout preview   # docs/images/layout_<id>.png
```

### 실행

맵은 텍스트 스크립트에서 다시 만들 수 있습니다 (조명만 담고, 창고는 실행 시 JSON으로 생성).

```bash
UnrealEditor-Cmd.exe <경로>/AmrFleetTwin.uproject -run=pythonscript -script="<경로>/Scripts/Editor/create_maps.py" -unattended -nullrhi
```

- `AmrFleetTwin.uproject`를 열고 플레이. 키: `C` 시점(상단 / 추적 / 자유), `=` `-` 시뮬레이션 배속, `P` 일시정지, `H` 관제 패널 숨김. 패널 버튼도 같은 동작
- 옵션: `-AmrScenario=scenarios/factory_v2_amr.json`, `-AmrScenario=scenarios/base_w1.json`, `-AmrLayout=f1_factory_warehouse|w1_loop`, `-AmrNav=rail|amr`, `-AmrCharge=off|critical|opportunity`, `-AmrDispatch=greedy|smart`, `-AmrHeatmap`, `-AmrShowAvoidance`, `-AmrRobots=12`, `-AmrWorkers=2`, `-AmrTraffic=off`, `-AmrSafety=fixed_large`, `-AmrSeed=2`, `-AmrTimeScale=4`, `-AmrChase=3`, `-AmrNoHUD`, `-AmrNoLink`
- 외부 주문만 받는 시나리오: `-AmrScenario=scenarios/wms_w1.json` (내부 주문 생성 없음, 4대)
- 화면: 로봇별 색 경로·예약 노드·적재 화물·SoC LED, ORCA 시안 회피 벡터(`-AmrShowAvoidance`), 정체 히트맵(`-AmrHeatmap`), 자동문·유지보수 구역, 안전 필드
- 헤드리스 1회 실행 (KPI JSON): `UnrealEditor-Cmd.exe <경로>/AmrFleetTwin.uproject -run=TwinFleetSim -Scenario=scenarios/factory_v2_amr.json -Out=Saved/Kpi/v2.json -unattended -nullrhi`
- 배치 실험: `cd python && uv run python -m amr_fleet_twin.experiments run ../experiments/e4_agv_vs_amr.json --ue-root D:/EpicGames/UE_5.8 --workers 4` ([experiments.md](docs/experiments.md))
- 무인 스크린샷: `UnrealEditor.exe <경로>/AmrFleetTwin.uproject -game -RenderOffscreen -windowed -ResX=1920 -ResY=1080 -AmrScenario=scenarios/factory_v2_amr.json -AmrShots=top,orbit -AmrShotDelay=16 -AmrShotUI`
- 프레임 녹화 (데모 영상): 같은 명령에 `-AmrRecord=8 -AmrRecordFps=10 -AmrRecordView=top|chase|orbit -AmrRecordWarmup=180 -AmrTimeScale=4`. 프레임마다 시뮬레이션을 정확히 (1/fps) × 배속만큼 진행하므로 PNG 시퀀스가 고르게 나옵니다. PNG → GIF/MP4는 `ffmpeg`
- PowerShell에서는 `-AmrScenario=scenarios/factory_v2_amr.json`처럼 `.`이 든 인자를 따옴표로 감싸야 합니다 (그대로 두면 `.json`이 별도 인자로 쪼개짐)
- 품질: `UnrealEditor-Cmd.exe AmrFleetTwin.uproject -ExecCmds="Automation RunTests TwinCore+TwinFleet;Quit" -unattended -nullrhi` (**43개**), `cd python && uv run pytest` (**34개**) + ROS 2 `colcon test` (**10개**). CI(GitHub Actions)는 Python·레이아웃·ROS 2 Jazzy 빌드를 자동 검증

### MQTT

UE는 MQTT에 직접 붙지 않고 **게이트웨이**를 거칩니다.

```
UE (Twin Bridge Relay 서비스, gRPC) ⇄ python -m twin_common.relay (paho) ⇄ MQTT 브로커 ⇄ 모의 WMS·대시보드
```

- UE 코드는 `FTwinRelayHub`(twin-core `TwinBridge`)에 구독할 토픽을 등록하고 발행합니다. 수신 메시지는 게임 스레드에서 `Drain()`으로 꺼냅니다.
- 게이트웨이는 UE가 등록한 구독을 브로커에 그대로 걸고, 양방향으로 메시지를 옮깁니다. UE나 브로커가 재시작돼도 다시 붙습니다.
- 측정: 왕복 p50 0.7 ms(UE 자기 루프), 연속 5,000개 손실·중복·순서 뒤바뀜 0. 엔진 내장 `MQTT` 플러그인은 수신 결함 때문에 채택하지 않았습니다. 상세: [docs/mqtt_spike.md](docs/mqtt_spike.md)
- 개발용 브로커는 Python `amqtt`입니다. Mosquitto 등 다른 브로커도 쓸 수 있습니다.
- 플릿 프로토콜(`amrtwin/v1`: 주문·ACK·상태·플릿 상태·이벤트·경보·KPI)과 모의 WMS 사용법: [docs/integration.md](docs/integration.md). 종단 시험 한 줄: `cd python && uv run python tools/link_e2e.py --ue-root <엔진 폴더>`

게이트웨이 자체 측정 (엔진 MQTT 플러그인 비교용 프로브):

```bash
# 1) 브로커 + 에코 클라이언트 (측정용)
cd python && uv run python tools/mqtt_spike.py
# 2) 게이트웨이
cd python && uv run python -m twin_common.relay --bridge 127.0.0.1:50051 --mqtt 127.0.0.1:1883 --name amr --status-topic amrtwin/v1/gateway/status
# 3) UE 프로브
UnrealEditor-Cmd.exe <경로>/AmrFleetTwin.uproject -run=TwinMqttProbe -Echo -Out=<경로>/mqtt_probe.json -unattended -nullrhi
```

## 범위와 한계

- **시뮬레이션 전용입니다.** 실제 AMR·설비 연동은 포함하지 않으며, 연결 지점(메시지 형식, ROS 규약 단위)만 설계합니다. 설비(PLC) 핸드셰이크는 아직 없습니다.
- 수치는 이 시뮬레이션 모델 기준의 상대 비교입니다. 운동학 모델이고, 작업자는 정해진 경로를 걸으며 양보하지 않습니다. 접촉은 기하적으로 겹쳤는지만 판정합니다.
- 교통 제어는 노드·corridor 예약 방식이라 레이아웃이 "경로는 노드에서만 만남, 노드 간격 ≥ 1.2 m"를 지켜야 합니다 (`layout check`가 확인).
- 배터리·충전, 포화 외 수요 패턴은 반영하지 않았습니다.

## 라이선스

MIT ([LICENSE](LICENSE)). `Plugins/TwinCore`(twin-core)는 자체 LICENSE와 THIRD_PARTY_NOTICES를 따릅니다.
