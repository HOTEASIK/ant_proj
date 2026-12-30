# Planner 비교

경로 1680개, 모두 성공한 쌍 274개. 표의 값은 중앙값

| 방식 | 실패 | 최소 여유 m | 방향 전환 도 | 길이 m | 계산 ms | 계산 95% ms |
|---|---|---|---|---|---|---|
| NavFnDijkstra | 0/280 | 0.45 | 87.50 | 4.20 | 0.40 | 1.3 |
| NavFnAstar | 0/280 | 0.45 | 106.40 | 4.21 | 0.33 | 1.0 |
| Smac2D | 0/280 | 0.39 | 94.45 | 4.09 | 1.31 | 3.3 |
| ThetaStar | 0/280 | 0.45 | 77.10 | 4.09 | 0.71 | 2.8 |
| SmacHybrid | 6/280 | 0.40 | 78.30 | 4.09 | 1.40 | 5.6 |
| SmacLattice | 2/280 | 0.40 | 71.05 | 4.15 | 2.72 | 6.6 |

끝까지 남은 방식: NavFnDijkstra, ThetaStar

**선정: NavFnDijkstra (동점이면 유지)**

NavFnDijkstra와의 짝 비교 (중앙값 차이, Holm 보정 p)

- min_clear_m: Friedman p=1e-71; SmacHybrid -0.014 (p=1e-20), SmacLattice -0.002 (p=3e-18), Smac2D -0.016 (p=4e-18), NavFnAstar +0.000 (p=4e-06), ThetaStar +0.000 (p=0.1)
- turn_deg: Friedman p=3e-59; ThetaStar -14.950 (p=1e-17), NavFnAstar +4.850 (p=6e-17), SmacHybrid -17.550 (p=1e-09), SmacLattice -13.400 (p=2e-08), Smac2D +2.350 (p=0.5)
- length_m: Friedman p=2e-121; ThetaStar -0.059 (p=4e-34), SmacHybrid -0.085 (p=4e-31), SmacLattice -0.072 (p=2e-30), Smac2D -0.055 (p=6e-21), NavFnAstar +0.007 (p=5e-11)
- time_ms: Friedman p=1e-223; SmacLattice +2.215 (p=5e-46), SmacHybrid +0.975 (p=2e-43), Smac2D +0.750 (p=4e-41), NavFnAstar -0.080 (p=7e-15), ThetaStar +0.200 (p=3e-13)
