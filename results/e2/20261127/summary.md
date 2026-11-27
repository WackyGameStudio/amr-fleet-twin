# E2 bottleneck: base layout vs alternating one-way rack aisles

- 질문: Where do robots queue on w1_base, and does making the rack aisles one-way (w1_loop) move the throughput ceiling?
- 기본 시나리오: `scenarios/base_w1.json` · 시드 [1, 2, 3] · 실행 24회 (실패 0)
- 엔진 5.8.4 · amr-fleet-twin 36bf2f9b54 + 미커밋 변경 · twin-core f5d9b141f7
- 입력 해시: `layouts/w1_base.json` 79b18b9ec812, `layouts/w1_loop.json` 160a354defa0, `robots/amr_small.json` acd94e2a48bf
- 소요 82.1 s (워커 3개)

| layout | robots | 주문/h | 로봇당 주문/h | 평균 사이클 s | 생산 시간 비율 | 교통 대기 비율 | 교착 | 보호 정지/h | 겹침 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| w1_base | 4 | 109.5 ± 0.6 | 27.4 ± 0.2 | 132 ± 1 | 84% | 16% | 0.0 | 0 | 0.0 |
| w1_base | 8 | 157.8 ± 4.1 | 19.7 ± 0.5 | 183 ± 2 | 61% | 39% | 2.7 ± 1.2 | 0 | 0.0 |
| w1_base | 12 | 149.8 ± 5.5 | 12.5 ± 0.5 | 286 ± 4 | 41% | 59% | 11.7 ± 4.2 | 0 | 0.0 |
| w1_base | 16 | 131.3 ± 4.1 | 8.2 ± 0.3 | 436 ± 13 | 29% | 71% | 25.3 ± 5.5 | 0 | 0.0 |
| w1_loop | 4 | 88.7 ± 2.3 | 22.2 ± 0.6 | 163 ± 4 | 95% | 5% | 0.0 | 0 | 0.0 |
| w1_loop | 8 | 150.2 ± 4.1 | 18.8 ± 0.5 | 191 ± 4 | 82% | 18% | 0.0 | 0 | 0.0 |
| w1_loop | 12 | 181.8 ± 4.5 | 15.2 ± 0.4 | 237 ± 6 | 67% | 33% | 0.0 | 0 | 0.0 |
| w1_loop | 16 | 189.5 ± 6.2 | 11.8 ± 0.4 | 305 ± 9 | 53% | 47% | 0.0 | 0 | 0.0 |

값은 시드 평균 ± 표준편차 (비율은 평균만). 겹침 = 로봇 풋프린트가 서로 겹친 횟수.

![throughput](throughput.png)
![wait_fraction](wait_fraction.png)

## 노드별 대기 (병목)

교통 대기 또는 보호 정지로 로봇이 서 있던 시간을, 그 로봇이 있던 노드에 쌓은 값입니다 (측정 구간 기준, 시간당 로봇·초, 시드 평균).

| robots | 조건 | 합계 s/h | 대기 상위 노드 (s/h) |
| ---: | :--- | ---: | :--- |
| 8 | w1_base | 11149 | E5 1300, W4 962, E4 951, E3 901 |
| 8 | w1_loop | 5151 | E5 777, E3 678, A2_5 547, E1 500 |
| 16 | w1_base | 41119 | W2 2676, W0 2605, W4 2515, E6 2282 |
| 16 | w1_loop | 26981 | A2_5 2364, A2_4 2057, E5 2001, A2_3 1725 |

![node_wait](node_wait.png)
