# AMR Fleet Twin

[![ci](https://github.com/WackyGameStudio/amr-fleet-twin/actions/workflows/ci.yml/badge.svg)](https://github.com/WackyGameStudio/amr-fleet-twin/actions/workflows/ci.yml)
[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

> UE5 pre-deployment validation testbed for AMR fleets — fleet sizing, bottleneck analysis, safety-throughput trade-off, external system integration over MQTT

한국어 | [English](README.en.md)

AMR을 현장에 투입하기 전에 **창고 레이아웃·로봇 대수·교통 규칙·안전 설정·외부 시스템 연동**을 Unreal Engine 5.8 시뮬레이션에서 정량 검증하는 테스트베드입니다. 관제 로직은 엔진 객체와 분리된 결정론 C++ 계층이라, 화면 실행과 헤드리스 배치 실험이 같은 코드로 같은 결과를 냅니다.

![control panel, 8 robots, sim x8](docs/media/amr_panel.gif)

**데모 영상 (77 s)**: [docs/media/amr_fleet_twin_demo.mp4](docs/media/amr_fleet_twin_demo.mp4) — 창고 전경, 관제 패널, 교통 제어 off/on 비교, 작업자와 안전 필드, 레이아웃 개선(E2), 100대 규모

## 한눈에

| 질문 | 결과 | 상세 |
| :--- | :--- | :--- |
| 몇 대가 적당한가 (E1) | 교통 제어 on: **8대에서 157.8 ± 4.1 주문/h로 최대**, 그 이상은 교착이 늘어 감소. off: 약 78 주문/h에서 정체, 수동 개입 급증 | [E1](docs/experiments.md#e1-대수-산정-1차) |
| 어디가 막히고, 고치면 얼마나 나아지나 (E2) | 병목은 양방향 랙 통로 입구. 통로를 교대 일방통행으로 바꾸면 **12대 이상에서 처리량 +21~44%**, 정점 157.8 → 189.5 주문/h, 교착 0. 4대에서는 −19% (돌아가는 거리) | [E2](docs/experiments.md#e2-병목과-레이아웃-개선) |
| 사람이 섞이면 (E3) | 작업자 3~6명 → 처리량 −14~21%. 안전 필드가 작업자 접촉을 55~75% 줄임. 남는 접촉은 옆에서 정지 거리 안으로 들어온 경우 | [E3](docs/experiments.md#e3-안전-필드--작업자-1차) |
| 상위 시스템과 붙으면 (연동) | 모의 WMS → MQTT → 트윈: 주문 **12/12 완료**, 잘못된 주문 거절, 재전송 시 중복 0, ACK 왕복 **p50 4.0 ms** | [integration.md](docs/integration.md) |
| 규모를 키우면 (P1) | 100대·배속 x8에서 프레임 5.5~6.4 ms. Unreal Insights로 찾은 UI 병목을 캐싱 → **게임 스레드 −30~40%** | [performance.md](docs/performance.md) |
| 믿을 수 있나 (품질) | 같은 시나리오·시드 → 같은 KPI·궤적 해시. E2의 `w1_base` 12회가 8일 전 E1과 해시까지 일치. UE Automation Test 33개, pytest 39개, CI | [실행](#실행) |

| E1 대수별 처리량 | E2 노드별 대기 (병목 지도) |
| :---: | :---: |
| ![E1](results/e1/20261119/throughput.png) | ![E2](results/e2/20261127/node_wait.png) |
| **E3 작업자 접촉 (안전 필드별)** | **P1 프레임·게임 스레드 시간** |
| ![E3](results/e3/20261119/worker_contacts.png) | ![P1](docs/images/p1_frame_ms.png) |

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

- **레이아웃** (`python -m amr_fleet_twin.layout`): 파라메트릭 생성기 → `layouts/*.json`. 단방향 순환 링, 랙 통로 4개(단일 차로), 스테이션 4·충전 도크 3·주차 2 스퍼, 속도 제한·작업자·금지 구역, 작업자 경로. 검증기가 랙 간섭, 강연결성, "경로는 노드에서만 만남·노드 간격 ≥ 1.2 m"를 확인. `w1_loop`는 랙 통로만 교대 일방통행
- **UE**: `TwinWarehouseActor`가 같은 JSON으로 창고를 만들고(인스턴스 메시), `TwinFleetSubsystem`이 고정 스텝(50 Hz) 시계로 플릿을 돌림
- **AMR**: 차동 구동 운동 모델(twin-core `TwinDiffDrive`) + 경로 추종(정지 거리 기반 속도 프로파일, 급회전은 정지 후 제자리 회전) + A*(이동 시간 + 회전 비용, 일방통행·속도 제한·금지 구역)
- **관제** (`FTwinFleetSim`, 엔진 객체 없음·결정론, [traffic_control.md](docs/traffic_control.md)): 주문·작업·매크로, 우선순위 → FIFO greedy 할당, 노드·corridor 예약 교통 제어, wait-for 사이클 교착 감지 → 재계획 또는 대피, KPI JSON(노드별 대기 포함)
- **안전** ([safety.md](docs/safety.md)): twin-core `TwinScan2D`(2D 레이저 스캐너, LaserScan 형식) + 속도 연동 보호·경고 필드 + 회전 필드. 감속 → 정지 → 자동 재출발, 30 s 넘게 정지하면 수동 개입으로 집계. 작업자 NPC는 경로 6개를 걷고 로봇에게 양보하지 않음(최악 가정)
- **실험** ([experiments.md](docs/experiments.md)): 시나리오 JSON + 실험 스펙(파라미터 행렬·시드) → Python 러너가 UE 커맨드릿을 병렬 실행 → 매니페스트(입력 해시·git 상태·엔진 버전)·요약 표·그래프·병목 지도
- **관제 UI** (UMG, 위젯 에셋 없이 C++): 실행 설정·시계·배속, KPI 타일, 로봇 표(클릭하면 추적 카메라), 주문 대기열, 경보 목록. 경보는 관제 계층의 이벤트 로그에서 읽으며, 이벤트 기록이 시뮬레이션 결과를 바꾸지 않음을 저장된 실행 재현으로 확인
- **외부 연동** ([integration.md](docs/integration.md)): 모의 WMS(REST) → MQTT → 게이트웨이 → 트윈 → ACK·진행 상태·플릿 상태·경보 회신. `order_id` 중복 제거 + WMS 재전송
- **ROS 2 Jazzy 연동** ([ros2.md](docs/ros2.md)): Linux C++17 패키지(`amr_fleet_interfaces`, `amr_fleet_ros2`)가 MQTT 버스를 구독해 `/tf`, `/amr_<id>/odom`, `/amr_<id>/scan`(`-AmrPublishScans` 선택 옵션), `/fleet/kpi`, `/diagnostics`, `/fleet/dispatch_order` 서비스를 제공하고, Ubuntu 24.04 ROS 2 CI로 자동 검증 ([ADR](docs/adr.md))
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
- 옵션: `-AmrScenario=scenarios/base_w1.json`, `-AmrLayout=w1_loop`, `-AmrRobots=8`, `-AmrWorkers=6`, `-AmrTraffic=off`, `-AmrSafety=fixed_large`, `-AmrSeed=2`, `-AmrTimeScale=4`, `-AmrChase=3`, `-AmrTextHUD`(이전 텍스트 오버레이), `-AmrNoHUD`, `-AmrNoLink`(외부 연동 끔)
- 외부 주문만 받는 시나리오: `-AmrScenario=scenarios/wms_w1.json` (내부 주문 생성 없음, 4대)
- 화면: 로봇별 색으로 경로(선)와 예약 노드(링), 교통 대기 중인 로봇은 빨간 원, 주행 중 안전 필드(경고 노랑, 보호 빨강, 침범 시 굵게)
- 헤드리스 1회 실행 (KPI JSON): `UnrealEditor-Cmd.exe <경로>/AmrFleetTwin.uproject -run=TwinFleetSim -Scenario=scenarios/base_w1.json -Robots=8 -Traffic=on -Out=Saved/Kpi/run.json -unattended -nullrhi`
- 배치 실험: `cd python && uv run python -m amr_fleet_twin.experiments run ../experiments/e1.json --ue-root <엔진 폴더>` ([experiments.md](docs/experiments.md))
- 무인 스크린샷: `UnrealEditor.exe <경로>/AmrFleetTwin.uproject -game -RenderOffscreen -windowed -ForceRes -ResX=1920 -ResY=1080 -AmrShots=top,chase -AmrShotDelay=12` (관제 패널 포함: `-AmrShotUI`)
- 프레임 녹화 (데모 영상): 같은 명령에 `-AmrRecord=10 -AmrRecordView=top|chase|orbit -AmrRecordWarmup=900 -AmrTimeScale=8`. 프레임마다 시뮬레이션을 정확히 (1/30 s) × 배속만큼 진행하므로, 렌더·저장이 느려도 PNG 시퀀스가 고르게 나옵니다. PNG → mp4는 ffmpeg
- PowerShell에서는 `-AmrScenario=scenarios/base_w1.json`처럼 `.`이 든 인자를 따옴표로 감싸야 합니다 (그대로 두면 `.json`이 별도 인자로 쪼개짐)
- 품질: `UnrealEditor-Cmd.exe AmrFleetTwin.uproject -ExecCmds="Automation RunTests TwinCore+TwinFleet;Quit" -unattended -nullrhi` (33개), `cd python && uv run pytest` (32개) + `uv run pytest ../Plugins/TwinCore/python/tests` (7개). CI(GitHub Actions)는 Python 계층과 레이아웃 생성기 일치를 검사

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
