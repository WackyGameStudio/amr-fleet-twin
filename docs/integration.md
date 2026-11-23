# 외부 연동: 모의 WMS ⇄ MQTT ⇄ 트윈

상위 시스템(WMS)이 MQTT로 주문을 넣고, 트윈이 ACK·진행 상태·플릿 상태·경보를 돌려주는 연동 시험 구성입니다. 프로토콜은 독자 설계이고 VDA 5050의 order / state / events 분리를 참고했습니다. **VDA 5050을 준수하지는 않습니다.**

## 구조

```
모의 WMS (Python)                       MQTT 브로커               게이트웨이                    UE 트윈
REST /orders ─► MockWms ── orders/submit ──►  amqtt  ──► twin_common.relay ── gRPC Relay ──► FTwinRelayHub
                 ▲  재전송·추적                (개발용)       (paho)                          │ 게임 스레드
                 └── ack / status / fleet/state / alarms ◄──────────────────────────────────── FTwinFleetLink ⇄ FTwinFleetSim
```

- UE는 MQTT에 직접 붙지 않습니다. 엔진 내장 MQTT 플러그인은 수신 결함 때문에 채택하지 않았고([mqtt_spike.md](mqtt_spike.md)), twin-core Relay 게이트웨이를 거칩니다.
- `FTwinFleetLink`(TwinFleet)는 엔진·네트워크와 무관한 프로토콜 코어입니다. 입력 메시지를 받아 주문을 넣고, 이벤트 로그(`FTwinFleetSim::GetEvents`)와 상태를 읽어 출력 메시지를 만듭니다. 그래서 Automation Test로 네트워크 없이 검증합니다.
- `UTwinFleetSubsystem`이 매 틱 **스텝 전에** 수신 메시지를 처리하고 **스텝 후에** 출력 메시지를 발행합니다. 모두 게임 스레드에서 실행합니다. `-AmrNoLink`이면 끕니다.

## 토픽 (`amrtwin/v1`)

| 토픽 | 방향 | QoS | 내용 |
| :--- | :--- | :---: | :--- |
| `orders/submit` | WMS → 트윈 | 1 | `{"order_id", "type": "transport"\|"move", "from", "to", "priority"?, "robot"?}` |
| `orders/<order_id>/ack` | 트윈 → WMS | 1 | `accepted` / `rejected` + `reason`(문제 전부를 한 번에) |
| `orders/<order_id>/status` | 트윈 → WMS | 1 | `queued` → `assigned` → `done` / `failed` + 로봇·시각 |
| `fleet/state` | 트윈 → | 0 | 로봇별 pose·속도·모드·주문, 대기열. 시뮬레이션 시간 2 Hz |
| `fleet/events` | 트윈 → | 1 | 모든 플릿 이벤트 (주문, 보호 정지, 수동 개입, 교착, 정체, 충돌, 작업자 접촉) |
| `alarms` | 트윈 → | 1 | warning·alarm 등급 이벤트 |
| `fleet/kpi` | 트윈 → | 0 | 누적 KPI. 시뮬레이션 시간 1 Hz |

- 트윈이 보내는 메시지 공통 헤더: `schema_version`, `seq`(링크 전체 일련번호), `sim_time`, `wall_time`(UTC ISO 8601)
- 좌표는 레이아웃 미터, ROS 규약 (x 동쪽, y 북쪽, yaw 반시계)
- 로봇 모드: `idle` `moving` `working` `returning` `recovering` `waiting`(교통 제어) `slow`(경고 필드) `protective_stop`

예:

```json
// WMS -> orders/submit
{"schema_version": 1, "order_id": "wms-000001", "type": "transport", "from": "A1_3", "to": "S1", "priority": 0}
// 트윈 -> orders/wms-000001/ack
{"schema_version": 1, "seq": 1201, "sim_time": 31.5, "wall_time": "2026-11-23T05:46:30.120Z", "order_id": "wms-000001", "result": "accepted"}
// 트윈 -> orders/wms-000001/status
{"schema_version": 1, "seq": 1530, "sim_time": 98.2, "wall_time": "...", "order_id": "wms-000001", "status": "done", "robot": "AMR-02",
 "created_s": 31.5, "assigned_s": 31.5, "done_s": 98.2}
```

## 신뢰성

MQTT QoS에 기대지 않고 애플리케이션 프로토콜로 보장합니다.

- **WMS:** `retry_s`(기본 2 s) 안에 ACK가 없으면 **같은 `order_id`로** 다시 보냅니다. `max_attempts` 뒤에는 `no_ack`로 끝냅니다.
- **트윈:** 이미 받은 `order_id`가 다시 오면 처음 보낸 ACK를 그대로 다시 보내고, 주문은 새로 만들지 않습니다.
- **상태 역행 방지:** QoS 1 재전달·순서 뒤바뀜이 있어도 WMS는 상태를 뒤로 돌리지 않습니다(`assigned` 뒤에 늦게 온 `queued` 무시).
- **검증 우선:** 주문은 트윈에 넣기 전에 모두 검증합니다. 노드·로봇·타입·우선순위·id 형식을 보고, 문제를 한 번에 모아 `rejected`로 답합니다. id는 토픽 단계가 되므로 `/` `+` `#`를 금지하고 64자 이하만 받습니다.

## 실행

```bash
cd python
uv run python -m amr_fleet_twin.wms broker                                   # 1) 개발 브로커 (amqtt, 127.0.0.1:1883)
UnrealEditor.exe <경로>/AmrFleetTwin.uproject -game -AmrScenario=scenarios/wms_w1.json   # 2) 트윈 (내부 주문 없음, 4대)
uv run python -m twin_common.relay --bridge 127.0.0.1:50051 --mqtt 127.0.0.1:1883 --name amr   # 3) 게이트웨이
uv run python -m amr_fleet_twin.wms serve --http 127.0.0.1:8080              # 4) 모의 WMS REST
curl -X POST http://127.0.0.1:8080/orders -d '{"from": "A1_3", "to": "S1"}'  #    주문 → 관제 패널에 표시
curl http://127.0.0.1:8080/orders/wms-000001                                 #    ACK·상태 이력
```

종단 시험을 한 줄로 실행합니다. 브로커, 헤드리스 트윈, 게이트웨이, 모의 WMS 데모를 띄우고 끝나면 모두 종료합니다.

```bash
uv run python tools/link_e2e.py --ue-root <엔진 폴더> --orders 12 --interval 1.5 --time-scale 4
```

## 종단 시험 결과 (2026-11-23, [results/link/20261123/demo.json](../results/link/20261123/demo.json))

조건: `wms_w1` (w1_base, 4대, 내부 주문 없음), 배속 x4, 주문 12건을 1.5 s 간격으로 전송, 로컬 amqtt 브로커, 같은 PC.

| 항목 | 결과 |
| :--- | :--- |
| 주문 완료 | **12 / 12** (`queued → assigned → done` 상태 메시지 각 3개) |
| 잘못된 주문 | `NO_SUCH_NODE` → `rejected`: "unknown node 'NO_SUCH_NODE' in 'to'" |
| 같은 id 재전송 | ACK 2회(원본 + 재전송), 상태 메시지 3개, 트윈 KPI 완료 12 = 전송 12 → **중복 주문 없음** |
| ACK 왕복 (WMS 기준 wall time) | p50 **4.0 ms**, p95 5.2 ms, 최대 21.3 ms (n = 12). 트윈 게임 틱 대기 포함 |
| 재전송 | 0 |
| 시뮬레이션 시간 (주문 몰림 포함) | 사이클 평균 123.6 s(최대 168.5 s), 대기 평균 87.3 s |
| 트윈 KPI (sim 420 s) | 102.9 주문/h, 가동률 88.3 %, 교통 대기 14 %, 보호 정지·충돌 0 |
| 게이트웨이 | push 실패 0, 트윈 수신 14 (주문 12 + 거절 1 + 재전송 1) |
| 형식 검증 | WMS가 받은 메시지 중 스키마 위반 0 |

테스트: UE Automation `AmrFleetTwin.TwinFleet.Link.*` 2개(ACK·중복 제거·검증, 상태 순서·state 2 Hz·KPI 1 Hz), pytest `tests/test_wms.py` 7개(프로토콜 검증, 재전송·no_ack, 상태 역행 방지, REST).

## 한계

- 개발용 브로커(amqtt), 로컬 단일 PC, 인증·TLS 없음
- ACK 지연은 표본 12개, 트윈 배속 x4에서 측정한 값. 손실·지연 주입 시험(E4)은 아직 안 함
- 설비(PLC) 핸드셰이크는 아직 없음. 스테이션 이송 시간은 레이아웃 고정값
- VDA 5050 비준수: 노드·엣지 시퀀스, `orderUpdateId`, 액션 등은 구현하지 않음
