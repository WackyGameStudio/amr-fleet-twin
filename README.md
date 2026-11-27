# AMR Fleet Twin

> UE5 pre-deployment validation testbed for AMR fleets — fleet sizing, bottleneck analysis, safety-throughput trade-off, external system integration over MQTT

AMR을 현장에 투입하기 전에 **창고 레이아웃·로봇 대수·교통 규칙·안전 설정·외부 시스템 연동**을 Unreal Engine 5.8 시뮬레이션에서 정량 검증하는 테스트베드입니다.

## 한눈에

| 항목 | 결과 | 상세 |
| :--- | :--- | :--- |
| 대수 산정 (E1) | 교통 제어 on: **8대에서 157.8 ± 4.1 주문/h로 최대**, 그 이상은 감소. off: 약 78 주문/h에서 정체·수동 개입 급증 | [experiments.md](docs/experiments.md) |
| 병목·레이아웃 개선 (E2) | 병목은 양방향 랙 통로 입구. 통로를 교대 일방통행으로 바꾸면 **12대 이상에서 처리량 +21~44%**, 정점 157.8 → 189.5 주문/h, 교착 0. 4대에서는 −19% (돌아가는 거리) | [experiments.md](docs/experiments.md#e2-병목과-레이아웃-개선) |
| 안전-생산성 (E3) | 작업자 3~6명 → 처리량 −14~21%. 안전 필드가 작업자 접촉을 55~75% 줄임 | [safety.md](docs/safety.md) |
| 외부 연동 | 모의 WMS → MQTT → 트윈: 주문 **12/12 완료**, 잘못된 주문 거절, 재전송 시 중복 0, ACK 왕복 **p50 4.0 ms** | [integration.md](docs/integration.md) |
| 규모·성능 (P1) | 100대·배속 x8에서 프레임 5.5~6.4 ms. Unreal Insights로 찾은 UI 병목을 캐싱 → **게임 스레드 −30~40%** | [performance.md](docs/performance.md) |
| 품질 | UE Automation Test 33개, pytest 38개. 같은 시드 → 같은 궤적 해시(결정론). 헤드리스 배치 실행 | 아래 "실행" |

```
모의 WMS (Python REST) ─ MQTT ─ 게이트웨이 ─ gRPC Relay ─┐
                                                          ▼
UE5 트윈: 결정론 관제 계층(할당·예약 교통 제어·교착 해소) + 안전 스캐너·필드 + 작업자 NPC + UMG 관제 UI
          └ 헤드리스 커맨드릿 → Python 실험 러너 → 매니페스트·KPI·그래프
```

![control panel](docs/images/b_control_panel_top.jpg)

## 목표

1. 독자 설계 창고 레이아웃에서 **로봇 대수별 처리량 곡선** → 적정 대수 산정
2. **병목 히트맵**으로 정체 지점을 찾고, 규칙·레이아웃 개선 전후 비교
3. 작업자가 섞인 현장에서 **안전 필드 설정과 처리량의 트레이드오프** 측정
4. 상위 시스템(WMS)·설비(PLC)를 **MQTT로 연결하는 연동 시험** (모의 설비는 별도 프로세스)

## 구조

```
AmrFleetTwin.uproject
Source/AmrFleetTwin/   프로젝트 전용 C++ (GameMode, 관제 UI)
Plugins/TwinFleet/     관제: 레이아웃, 작업 할당, 교통 제어, 안전 필드, KPI, MQTT 링크
Plugins/TwinCore/      공통 플러그인 (git submodule: twin-core)
layouts/ robots/       레이아웃·로봇 사양 JSON
scenarios/ experiments/  실행 조건(시나리오)과 실험 스펙
results/               실험 결과 (매니페스트, 실행별 시나리오·KPI, 요약)
python/                레이아웃 생성, 실험 러너·분석, 모의 WMS·PLC (uv 프로젝트)
docs/                  설계·실험 문서
```

## 현재 상태 (v1)

| 레이아웃 (`w1_base`) | UE 상단 뷰 (8대, 교통 제어 on) | 추적 카메라 |
| :---: | :---: | :---: |
| ![layout](docs/images/layout_w1_base.png) | ![top](docs/images/b_warehouse_v1_top.jpg) | ![chase](docs/images/b_warehouse_v1_chase.jpg) |

- **레이아웃**: Python 파라메트릭 생성기 → `layouts/*.json`
  - 도로: 단방향 순환 링
  - 랙 통로 4개 (단일 차로 corridor)
  - 스퍼: 스테이션 4, 충전 도크 3, 주차 2
  - 구역: 속도 제한·작업자·금지 구역, 작업자 경로
  - `w1_loop`: 랙 통로를 교대 일방통행으로 바꾼 개선안 후보
- **UE**: `TwinWarehouseActor`가 같은 JSON으로 창고를 만들고(인스턴스 메시), `TwinFleetSubsystem`이 고정 스텝 시계로 플릿을 돌림
- **AMR**: 차동 구동 운동 모델(twin-core `TwinDiffDrive`) + 경로 추종 + A*
  - 경로 추종: 급회전은 정지 후 제자리 회전, 정지 거리 기반 속도 프로파일, 교통 제어 hold point
  - A*: 이동 시간 + 회전 비용, 일방통행·속도 제한·금지 구역 반영
- **관제** (`FTwinFleetSim`, 엔진 객체 없음·결정론): [docs/traffic_control.md](docs/traffic_control.md)
  - 주문: Order·Task·Macro, 우선순위 → FIFO greedy 할당, 특정 로봇 지정 주문
  - 교통 제어: 노드·corridor 예약 (on/off)
  - 교착: wait-for 사이클 감지 → 재계획 또는 대피
  - KPI JSON 리포트
- **안전** ([docs/safety.md](docs/safety.md)): twin-core `TwinScan2D`(2D 레이저 스캐너, LaserScan 형식) + 속도 연동 보호·경고 필드 + 회전 필드
  - 필드 상태 기계: 감속 → 정지 → 자동 재출발
  - 30 s 넘게 정지하면 수동 개입으로 집계
- **실험** ([docs/experiments.md](docs/experiments.md)): 시나리오 JSON + 실험 스펙 → Python 러너가 UE 헤드리스 배치 실행 → 매니페스트·요약 표·그래프
- **작업자** ([docs/safety.md](docs/safety.md#작업자)): 경로 6개를 왕복하는 작업자 NPC (스테이션 작업자, 통로 피커, 횡단보도). 로봇에게 양보하지 않는 최악 가정
- **E1 대수 산정 1차** (시드 3, 30회): 교통 제어 on은 8대에서 157.8 ± 4.1 주문/h로 최대, 그 이상은 감소. off는 약 78 주문/h에서 멈추고 수동 개입이 급증. on에서는 보호 정지 0, 겹침 0
- **E3 안전-생산성 1차** (시드 3, 27회):
  - 작업자 3~6명이면 처리량 14~21% 감소
  - 안전 필드는 작업자 접촉을 55~75% 줄임
  - 사람이 있을 때 고정 대형 필드가 속도 연동 필드보다 나쁘지 않았음
  - 남은 접촉은 사람이 옆에서 정지 거리 안으로 들어온 경우 (필드에 사람 접근 속도 미반영)
- **관제 UI** (UMG, 위젯 에셋 없이 C++로 구성): 실행 설정·시계·배속 버튼, KPI 타일, 로봇 표(클릭하면 추적 카메라), 주문 대기열, 경보 목록
  - 경보는 관제 계층의 **이벤트 로그**(`FTwinFleetSim::GetEvents`)에서 읽음: 주문 접수·할당·완료·실패, 보호 정지, 수동 개입, 교착, 정체, 충돌, 작업자 접촉. 같은 로봇의 같은 경보는 한 줄로 묶음(×N)
  - 이벤트 기록은 시뮬레이션 결과를 바꾸지 않음: E1 저장 결과 2건을 다시 돌려 KPI·궤적 해시가 같음을 확인
- **외부 연동** ([docs/integration.md](docs/integration.md)): 모의 WMS(Python, REST)가 MQTT로 주문 → 게이트웨이 → 트윈 → ACK·진행 상태·플릿 상태·경보 회신. `order_id` 중복 제거 + WMS 재전송으로 신뢰성 확보
  - 종단 시험 (주문 12건, x4): 12/12 완료, 잘못된 노드 거절, 같은 id 재전송 시 중복 주문 없음, ACK 왕복 p50 4.0 ms / p95 5.2 ms
- **규모·성능 P1** ([docs/performance.md](docs/performance.md)): 대형 창고 `w2_large`(80 × 50 m)에서 25/50/100대 × x1/x8 프레임·스레드 시간. Insights 분석 → 관제 패널 `UInvalidationBox` 캐싱 → Slate 프리패스·페인트 −87%, 게임 스레드 −30~40%. 프레임은 렌더·GPU 상한이라 FPS 변화는 잡음 수준
  - 실행: `cd python && uv run python tools/perf_p1.py --ue-root <엔진 폴더> --label after` (`-AmrPerf`, `-trace=cpu,frame`)
- **E2 병목·레이아웃 개선** ([docs/experiments.md](docs/experiments.md#e2-병목과-레이아웃-개선)): 노드별 대기 지도로 `w1_base`의 병목(양방향 랙 통로 입구)을 찾고, 교대 일방통행 `w1_loop`와 비교. 12대 이상에서 처리량 +21~44%, 교착 0. 새 병목은 동쪽 레인 합류점
- 다음 단계: 모의 PLC 핸드셰이크, E2 후속(합류점 우선순위), 렌더 스레드(로봇 ISM화)

### 레이아웃

```bash
cd python
uv run python -m amr_fleet_twin.layout gen       # layouts/*.json 생성 (프리셋)
uv run python -m amr_fleet_twin.layout check     # 검증: 랙 간섭, 강연결성, 참조
uv run python -m amr_fleet_twin.layout preview   # docs/images/layout_<id>.png
```

## 시작하기

요구 사항: Unreal Engine 5.8, Visual Studio 2022 이상 (C++ 빌드), Git LFS, [uv](https://docs.astral.sh/uv/)

```bash
git lfs install
git clone --recurse-submodules <이 저장소 URL>
python Plugins/TwinCore/Scripts/sync_third_party.py   # gRPC 사전 빌드 (처음 한 번, SHA-256 확인)
cd python && uv sync
```

### 실행

맵은 텍스트 스크립트에서 다시 만들 수 있습니다 (조명만 담고, 창고는 실행 시 JSON으로 생성).

```bash
UnrealEditor-Cmd.exe <경로>/AmrFleetTwin.uproject -run=pythonscript -script="<경로>/Scripts/Editor/create_maps.py" -unattended -nullrhi
```

- `AmrFleetTwin.uproject`를 열고 플레이. 키: `C` 시점(상단 / 추적 / 자유), `=` `-` 시뮬레이션 배속, `P` 일시정지, `H` 관제 패널 숨김. 패널 버튼도 같은 동작
- 옵션: `-AmrScenario=scenarios/base_w1.json`, `-AmrLayout=w1_loop`, `-AmrRobots=8`, `-AmrWorkers=6`, `-AmrTraffic=off`, `-AmrSafety=fixed_large`, `-AmrSeed=2`, `-AmrTimeScale=4`, `-AmrChase=3`, `-AmrTextHUD`(이전 텍스트 오버레이), `-AmrNoHUD`, `-AmrNoLink`(외부 연동 끔)
- 외부 주문만 받는 시나리오: `-AmrScenario=scenarios/wms_w1.json` (내부 주문 생성 없음, 4대)
- 화면:
  - 로봇별 색으로 경로(선)와 예약 노드(링)
  - 교통 대기 중인 로봇은 빨간 원
  - 주행 중 안전 필드: 경고는 노랑, 보호는 빨강. 침범 시 굵게 표시
- 헤드리스 1회 실행 (KPI JSON): `UnrealEditor-Cmd.exe <경로>/AmrFleetTwin.uproject -run=TwinFleetSim -Scenario=scenarios/base_w1.json -Robots=8 -Traffic=on -Out=Saved/Kpi/run.json -unattended -nullrhi`
- 배치 실험: `cd python && uv run python -m amr_fleet_twin.experiments run ../experiments/e1.json --ue-root <엔진 폴더>` ([docs/experiments.md](docs/experiments.md))
- 무인 스크린샷: `UnrealEditor.exe <경로>/AmrFleetTwin.uproject -game -RenderOffscreen -ResX=1600 -ResY=900 -AmrShots=top,chase -AmrShotDelay=12` (관제 패널 포함: `-AmrShotUI`)

### MQTT

UE는 MQTT에 직접 붙지 않고 **게이트웨이**를 거칩니다.

```
UE (Twin Bridge Relay 서비스, gRPC) ⇄ python -m twin_common.relay (paho) ⇄ MQTT 브로커 ⇄ 모의 WMS·PLC·대시보드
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

- **시뮬레이션 전용입니다.** 실제 AMR·설비 연동은 포함하지 않으며, 연결 지점(메시지 형식, ROS 규약 단위)만 설계합니다.
- 수치는 이 시뮬레이션 모델 기준의 상대 비교입니다. 운동학 모델이고, 작업자는 정해진 경로를 걸으며 양보하지 않습니다. 접촉은 기하적으로 겹쳤는지만 판정합니다.
- 교통 제어는 노드·corridor 예약 방식이라 레이아웃이 "경로는 노드에서만 만남, 노드 간격 ≥ 1.2 m"를 지켜야 합니다 (`layout check`가 확인).
