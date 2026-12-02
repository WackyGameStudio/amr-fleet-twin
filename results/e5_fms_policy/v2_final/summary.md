# E5 FMS Dispatch & Battery Management Policy on f1_factory_warehouse

- 질문: Does SmartFMS (congestion + SoC + aging + capability dispatch) combined with opportunity charging reduce line starvation and sustain higher battery SoC than greedy FIFO + critical-only charging?
- 기본 시나리오: `scenarios/factory_v2_amr.json` · 시드 [1, 2, 3] · 실행 12회 (실패 0)
- 엔진 5.8.4 · amr-fleet-twin eb94b43b6d + 미커밋 변경 · twin-core 77f00bb0a9
- 입력 해시: `layouts/f1_factory_warehouse.json` 928ca6a430cb, `robots/amr_tote.json` f5a69383df3a
- 소요 66.6 s (워커 4개)

| dispatch_policy | charge_policy | 주문/h | 교통 대기 비율 | 교착 | 충전 시간 s | 평균 잔량 | 저전력 경보 | 라인 결품 s |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| greedy | critical | 148.2 ± 11.2 | 12% | 15.3 ± 6.0 | 2056.3 ± 161.7 | 57.0% | 10.0 | 3288.3 ± 353.5 |
| greedy | opportunity | 131.8 ± 40.4 | 8% | 14.3 ± 9.9 | 1822.8 ± 1047.6 | 50.9% | 5.0 ± 1.0 | 3921.1 ± 1514.1 |
| smart | critical | 133.3 ± 14.6 | 12% | 15.3 ± 2.1 | 1869.3 ± 234.4 | 55.0% | 9.3 ± 0.6 | 3630.8 ± 307.4 |
| smart | opportunity | 127.4 ± 41.2 | 9% | 10.3 ± 6.5 | 1783.1 ± 1003.0 | 50.2% | 5.0 ± 1.0 | 3984.2 ± 1795.4 |

값은 시드 평균 ± 표준편차 (비율은 평균만). 겹침 = 로봇 풋프린트가 서로 겹친 횟수.

![throughput](throughput.png)
![starvation_s](starvation_s.png)
![mean_soc](mean_soc.png)
