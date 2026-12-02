# E4 AGV (rail) vs Hybrid AMR (ORCA + smooth corners + dynamic reroute) on f1_factory_warehouse

- 질문: How much does hybrid AMR navigation improve throughput and cut deadlocks/wait share vs rail AGV mode in a mixed factory-warehouse with dynamic obstacles and human workers?
- 기본 시나리오: `scenarios/factory_v2_amr.json` · 시드 [1, 2, 3] · 실행 12회 (실패 0)
- 엔진 5.8.4 · amr-fleet-twin eb94b43b6d + 미커밋 변경 · twin-core 77f00bb0a9
- 입력 해시: `layouts/f1_factory_warehouse.json` 928ca6a430cb, `robots/amr_tote.json` f5a69383df3a
- 소요 59.5 s (워커 4개)

| nav_mode | workers | 주문/h | 교통 대기 비율 | 교착 | 보호 정지/h | 겹침 | 국지 회피 | 동적 재경로 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| rail | 0 | 66.7 ± 3.9 | 43% | 76.0 ± 16.1 | 102 ± 12 | 0.0 | 0.0 | 0.0 |
| rail | 2 | 62.2 ± 8.9 | 42% | 75.3 ± 16.6 | 103 ± 15 | 0.0 | 0.0 | 0.0 |
| amr | 0 | 174.8 ± 11.4 | 19% | 20.0 ± 5.3 | 104 ± 47 | 1.0 ± 1.0 | 406.7 ± 46.7 | 295.3 ± 42.9 |
| amr | 2 | 146.7 ± 19.8 | 17% | 15.7 ± 2.1 | 438 ± 359 | 3.0 ± 4.4 | 400.0 ± 48.7 | 373.7 ± 126.8 |

값은 시드 평균 ± 표준편차 (비율은 평균만). 겹침 = 로봇 풋프린트가 서로 겹친 횟수.

![throughput](throughput.png)
![deadlocks](deadlocks.png)
![wait_fraction](wait_fraction.png)
