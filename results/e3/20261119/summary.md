# E3 safety vs productivity: workers x safety field configuration

- 질문: With people on the floor, what do the safety fields cost in throughput, and what do they prevent?
- 기본 시나리오: `scenarios/base_w1.json` · 시드 [1, 2, 3] · 실행 27회 (실패 0)
- 엔진 5.8.4 · amr-fleet-twin (커밋 없음) · twin-core 3d613ad79f + 미커밋 변경
- 입력 해시: `layouts/w1_base.json` 79b18b9ec812, `robots/amr_small.json` acd94e2a48bf
- 소요 47.9 s (워커 3개)

| workers | safety | 주문/h | 생산 시간 비율 | 보호 정지/h | 감속 시간 비율 | 작업자 보호 정지/h | 작업자 접촉 | 근접(<0.3 m)/h | 작업자 최소 이격 m |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | off | 157.8 ± 4.1 | 61% | 0 | 0% | 0 | 0.0 | 0 | -1.00 |
| 0 | fixed_large | 153.1 ± 5.4 | 61% | 81 ± 7 | 19% | 0 | 0.0 | 0 | -1.00 |
| 0 | speed_linked | 157.8 ± 4.1 | 61% | 0 | 0% | 0 | 0.0 | 0 | -1.00 |
| 3 | off | 157.8 ± 4.1 | 61% | 0 | 0% | 0 | 20.0 ± 2.6 | 137 ± 7 | -0.41 ± 0.11 |
| 3 | fixed_large | 135.3 ± 5.0 | 55% | 298 ± 17 | 22% | 229 ± 18 | 5.0 ± 1.0 | 106 ± 10 | -0.09 ± 0.04 |
| 3 | speed_linked | 135.3 ± 7.2 | 55% | 229 ± 13 | 1% | 229 ± 13 | 9.0 ± 3.6 | 170 ± 13 | -0.09 ± 0.04 |
| 6 | off | 157.8 ± 4.1 | 61% | 0 | 0% | 0 | 36.7 ± 4.2 | 246 ± 3 | -0.48 ± 0.01 |
| 6 | fixed_large | 130.2 ± 3.5 | 54% | 414 ± 29 | 22% | 356 ± 32 | 10.3 ± 3.5 | 185 ± 5 | -0.21 ± 0.11 |
| 6 | speed_linked | 125.5 ± 5.5 | 52% | 413 ± 42 | 2% | 413 ± 42 | 11.0 ± 5.3 | 293 ± 25 | -0.21 ± 0.10 |

값은 시드 평균 ± 표준편차 (비율은 평균만). 겹침 = 로봇 풋프린트가 서로 겹친 횟수.

![throughput](throughput.png)
![worker_contacts](worker_contacts.png)
![protective_h](protective_h.png)
