# MQTT 스파이크 — UE 5.8 엔진 내장 MQTT 플러그인 평가

> 2026-11-18 · 대상: `Engine/Plugins/Protocols/MQTT` (MQTTCore, Experimental, 기본 비활성)
> 도구: `-run=TwinMqttProbe` 커맨드릿 (`-Transport=relay|plugin`), `python/tools/mqtt_spike.py` (amqtt 0.12.2 브로커 + paho-mqtt 2.2.0 에코)
> 원시 결과: `Saved/Spike/*.json` (git 제외)

## 결론

**엔진 플러그인은 이 프로젝트의 UE 쪽 MQTT 경로로 쓰지 않는다.** 송신은 동작하지만 수신 경로에 크래시 2건과 신뢰성 결함이 있다. 관제 시나리오(외부 주문 수신, 설비 응답 수신)에서 크래시가 나면 실험과 데모가 모두 무너진다.

**채택: 게이트웨이 방식 (11/18).** UE ↔ Twin Bridge `Relay` 서비스(gRPC) ↔ `python -m twin_common.relay`(paho) ↔ 브로커. 같은 프로브로 측정한 결과 아래 [게이트웨이 측정](#게이트웨이-측정-relay) 참고.

```
UE (FTwinRelayHub) ──Relay.Open (server stream)──▶ gateway ──paho──▶ broker
                   ◀──Relay.Push (client stream)── gateway ◀──paho──
```

## 게이트웨이 측정 (relay)

같은 PC, amqtt 0.12.2 브로커, 게이트웨이와 에코는 Python 3.12 / paho-mqtt 2.2.0, 200회 왕복.

| 항목 | 256 B | 2 KB |
| :--- | ---: | ---: |
| 자기 루프 QoS 0 왕복 p50 / p95 | 0.68 / 1.24 ms | 0.56 / 0.88 ms |
| 자기 루프 QoS 1 왕복 p50 / p95 | 0.70 / 1.12 ms | 0.59 / 0.87 ms |
| Python 에코 경유 왕복 p50 / p95 | 1.34 / 1.84 ms | 1.21 / 1.65 ms |
| 연속 1,000개 (QoS 0 / 1): 손실·중복·순서 뒤바뀜 | 0 / 0 / 0 | 0 / 0 / 0 |
| 연속 1,000개 처리량 (QoS 0 / 1) | 3,562 / 3,270 msg/s | 3,903 / 3,681 msg/s |

- 연속 5,000개 (256 B): 손실·중복·순서 뒤바뀜 0, 2,942 / 2,894 msg/s.
- retained 수신 정상 (retain 플래그 유지), 한글 UTF-8 페이로드 정상.
- UE 시작 후 게이트웨이 재접속까지 0.5~0.65 s (게이트웨이 gRPC 재접속 백오프 상한 1 s).
- 엔진 플러그인(60 Hz 기본) 대비 왕복 지연 약 1/25, 수신 크래시 없음.

### 구현 중 발견한 것

| 문제 | 원인 | 대응 |
| :--- | :--- | :--- |
| 첫 구독 메시지에서 UE 크래시 (`RepeatedPtrField` 소멸자, access violation) | 사전 빌드 protobuf DLL과 UE 모듈이 서로 다른 힙 사용. repeated 필드는 DLL 안에서 할당되고 모듈 쪽 인라인 코드에서 해제됨 | proto에서 repeated 필드 제거 (구독 1건 = envelope 1개, Push는 client stream). 문자열은 (포인터, 길이)로 설정해 DLL이 할당·해제 |
| 스트림 메시지가 스트림 종료 시점에야 도착 | `WriteOptions::set_buffer_hint()` 사용 시 묶음이 끝까지 보류됨 | 일반 Write로 변경 |
| 게이트웨이가 UE 시작 후 13 s 뒤에 접속 | gRPC 채널 재접속 백오프가 UE가 꺼져 있는 동안 누적 | 게이트웨이 채널 백오프 200 ms~1 s |

## 엔진 플러그인 측정 (같은 PC, 브로커 127.0.0.1:1883, 페이로드 256 B, 200회)

| 항목 | PublishRate 60 (기본) | PublishRate 500 |
| :--- | ---: | ---: |
| 연결 (CONNACK까지) | 16.4 ms | 3.3 ms |
| 자기 루프 QoS 0 왕복 p50 / p95 | 16.8 / 17.7 ms | 2.0 / 2.6 ms |
| 자기 루프 QoS 1 송신 왕복 p50 / p95 | 33.6 / 34.5 ms | 4.0 / 4.2 ms |
| Python 에코 경유 왕복 p50 / p95 | 33.6 / 34.5 ms | 4.0 / 4.5 ms |
| 손실 | 0 / 600 | 0 / 600 |

- 지연은 연결 스레드 루프 주기(`UMQTTClientSettings::PublishRate`, Hz)가 지배한다. 루프마다 대기 중인 송신을 모두 보내므로 메시지 수 상한이 아니라 홉당 지연 단위다.
- 일정 속도 수신 (20 Hz × 200, 10 s): 손실 0, 중복 0. 단, QoS 1로 보낸 쪽에서 **순서 뒤바뀜 8/200**, 실행 중 **데이터 레이스 ensure** 1회.
- 연속 수신 (1000개를 몰아서 송신): **크래시** (아래 2번).

## 발견한 결함 (UE 5.8 소스와 재현으로 확인)

| # | 결함 | 영향 | 근거 |
| :---: | :--- | :--- | :--- |
| 1 | 수신 패킷 타입을 고정 헤더 첫 바이트 전체(플래그 포함)로 비교 | QoS ≥ 1 또는 retain 플래그가 붙은 수신 PUBLISH가 "알 수 없는 타입" 분기로 가서 이름 조회 `TMap` assert → **연결 스레드 크래시** | 재현: retained 메시지 구독 직후 크래시 (`-Retained`). `FMQTTFixedHeader::GetPacketType()`, `FMQTTConnection::HandleMessage()` |
| 2 | TCP 수신을 패킷 경계로 재조립하지 않음 | 한 번의 읽기에 패킷이 잘려 들어오면 다음 헤더를 잘못 읽어 **크래시** | 재현: 연속 수신 중 10,053 B 청크에서 크래시 (281 B 패킷 35.8개 분량 → 마지막 패킷이 잘림). `FMQTTConnection::ProcessMessages()` |
| 3 | 수신 QoS 1에 PUBACK을 보내지 않음 | 수신 QoS 1 보장이 성립하지 않음 | `FMQTTConnection::HandlePublish()`의 `@todo` |
| 4 | 수신 메시지마다 TaskGraph 작업으로 전달 | 수신 순서 보장 없음, 델리게이트 동시 브로드캐스트로 데이터 레이스 감지 (추정) | 측정: 순서 뒤바뀜 8/200, `MTAccessDetector` ensure |
| 5 | `Publish(FString)`이 페이로드 길이를 UTF-8 바이트가 아니라 글자 수로 계산 | 한글 등 비 ASCII 페이로드가 잘림 (45 B → 25 B) | 측정. `FTwinMqttLink`는 직접 UTF-8로 변환해 회피 |
| 6 | 클라이언트 ID를 브로커 URL에서 결정적으로 생성 | 같은 브로커에 UE 프로세스 2개가 붙으면 ID가 같아 앞 연결이 끊김 | `FMQTTClient::Connect()` (`URL.ToGuid()`) |
| 7 | LWT(유언 메시지)가 공개 API에 없음 | 연결 끊김 알림을 브로커에 맡길 수 없음 | 공개 `Connect(bool)`에 Will 인자 없음 |

## 우회 조건으로 쓴다면 (참고)

- UE는 QoS 0으로만 구독 (브로커가 전달을 QoS 0으로 낮춤 → 1번 회피)
- UE가 구독하는 토픽에는 retained 금지 (1번)
- 수신은 저속·소량만 (2번 위험은 남음)
- 신뢰성은 애플리케이션 계층 ACK·재전송·`order_id` 중복 제거, 순서는 `seq`로 복원
- `PublishRate`를 200~500으로 올려 지연 단축

조건이 많고 2번 크래시 위험이 남기 때문에 채택하지 않는다.

## 대안 (검토 당시)

| 대안 | 내용 | 장점 | 단점 |
| :--- | :--- | :--- | :--- |
| A. 게이트웨이 (gRPC 경유) | UE ↔ twin-core gRPC 범용 relay(publish·subscribe 스트림) ↔ Python 게이트웨이(paho) ↔ 브로커 | 검증된 gRPC 경로 재사용 (왕복 0.3~0.4 ms), MQTT는 성숙한 라이브러리가 처리, relay는 C 프로젝트에서도 재사용. 산업 현장의 에지 게이트웨이 구조와 같음 | 실행할 프로세스 하나 추가 |
| B. 자체 경량 클라이언트 | `FSocket` 기반 MQTT 3.1.1 부분 구현 (CONNECT, SUBSCRIBE, PUBLISH QoS 0/1 + PUBACK, PING, 스트림 재조립) | 추가 프로세스 없음 | 프로토콜 정확성을 직접 책임짐, 테스트 부담 |
