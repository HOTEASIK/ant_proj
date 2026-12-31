# MPPI 조정

- 작성: 2026-12-31. 본선 1위였던 MPPI(`MPPI_s2a5`)를 기준으로 삼아 값을 조정한다.
- **시뮬레이션 전용이다.** 도메인 79, 이 PC 안에서만 통신한다. 실제 로봇은 움직이지 않는다.
- 이 문서의 3~4절(무엇을 바꾸고 어떻게 고르나)은 조정 결과를 보기 전에 썼다. 시험 주행 4회 뒤, 조정을 시작하기 전에 한 번 고쳤다: A의 값 6 → 11. 처음에는 경로 점 간격을 0.05 m로 잘못 보았다. `result/pilot.csv`와 블록 4900의 rosbag은 6으로 달린 것이다.
- 근거 표시: [공식] Nav2 1.3.14 README, [소스] 같은 버전의 코드, [논문], [계산], [측정], [판단]

## 1. 고치고 싶은 것
| 지금까지 본 것 [측정] | 자료 |
|---|---|
| 60 cm 틈에서 10회 중 1회 못 지나감, 45 cm 틈에서 충돌 1회 | 가림 단계 |
| 옛 경기장에서 상자 앞에 약 40초 갇혔다가 나오며 충전독을 침 | 맵 단계 |
| RPP보다 약 4초 느림 | 본선 |

부드러움(가감속 0.07 m/s²)은 가장 좋았으므로 지킨다.

## 2. 자료에서 찾은 것
MPPI는 매번 궤적을 많이(지금 2,000개) 만들어 점수를 매기고, 점수가 좋은 것에 무게를 두어 평균한다.

| 값 | 지금 | 자료의 말 | 우리에게 뜻하는 것 |
|---|---|---|---|
| `PathAlignCritic.offset_from_furthest` | 20 | 최고 속도로 가는 거리의 약 30%가 좋다. `예측 시간 × 최고 속도 / 경로 점 간격 / 3`. 너무 크면 아예 안 켜질 수 있고, 5처럼 너무 작으면 출발할 때 나쁘게 끼어든다 [공식] | 경로 점 간격은 0.025 m다 (시험 주행 rosbag) [측정]. 2.8 × 0.3 / 0.025 / 3 = **11.2** [계산]. 최고 속도에서는 약 34점까지 내다보므로 20이어도 켜진다. 약 0.18 m/s보다 느리면 20점에 닿지 못해 **느릴 때(출발, 좁은 곳) 꺼진다** [계산]. 11이면 약 0.10 m/s부터 켜진다 |
| `open_loop` | false | 가속 한도가 낮고 바퀴 odom이 늦어 처음 상태를 잘못 볼 때 유용하다 [공식] | 우리 가속 한도는 0.5 m/s²로 낮다 |
| `temperature` | 0.3 | 0에 가까울수록 점수가 좋은 궤적에 집중한다 [공식]. 0으로 가면 한 궤적에 몰리고 커지면 모두 평균에 가깝다 [논문 1]. 높으면 탐색이 지나쳐 실패하기 쉽고 낮으면 대체로 점수가 높지만, 중간에서 불안정했다 (다른 과제) [논문 2]. 낮추면 빨리 수렴하지만 표본이 더 필요하다 [논문 3] | 낮춰 볼 만하다. 맞는 값은 점수의 크기에 따라 달라 직접 재야 한다 |
| `PathFollowCritic.cost_weight` | 5.0 | 비용이 있는 곳에 들어가지 않으려 하면 올린다. 지나치게 올리지 말고 균형을 맞춘다 [공식] | 좁은 틈 앞에서 망설이는 것과 맞는다 |
| `model_dt`, `time_steps` | 0.05, 56 | `model_dt`는 제어 주기(20 Hz면 0.05)와 같게 [공식] | 이미 맞다. 그대로 둔다 |
| 비용 지도 크기 | 3 m | 반경이 예측 거리보다 커야 한다 [공식] | 1.5 m > 0.84 m. 이미 맞다 |
| `vx_std` | 0.2 | – | 앞서 0.1에서 0.2로 올려 속도 문제를 풀었다 [측정]. 그대로 둔다 |
| `gamma`, `iteration_count` | 0.015, 1 | 바꿀 일이 거의 없다. 반복은 1로 두고 표본을 늘리는 편이 낫다 [공식] | 그대로 둔다 |

자료
- [공식] Nav2 MPPI README (Jazzy): <https://api.nav2.org/nav2-jazzy/html/md_nav2_mppi_controller_README.html>
- [소스] `path_align_critic.cpp` 등: <https://github.com/ros-navigation/navigation2/tree/1.3.14/nav2_mppi_controller>
- [논문 1] Williams 외, Information Theoretic Model Predictive Control: <https://arxiv.org/abs/1707.02342>
- [논문 2] Guzman 외, Heteroscedastic Bayesian Optimisation for Stochastic MPC, IEEE RA-L 2020: <https://arxiv.org/abs/2010.00202>
- [논문 3] Yi 외, CoVO-MPC, 2024: <https://arxiv.org/abs/2401.07369>
- 참고: Ruhe 외, OmniMPPI. 바퀴 두 개 로봇의 Nav2 MPPI에서 표본 수, 잡음, temperature를 자동으로 조정했다. 공개된 쪽에는 값과 수치가 없다: <https://proximityrobotics.github.io/OmniMPPI>

## 3. 무엇을 바꾸나
네 값을 한꺼번에 바꾸면 무엇 덕분인지 모르고, 하나씩만 바꾸면 많이 달려야 한다. 그래서 2^(4-1) 부분 요인으로 8묶음을 달린다 (`sets.yaml`). 네 값의 효과를 따로 볼 수 있다. 다만 두 값이 함께 내는 효과는 둘씩 섞여 보인다.

| | 지금 | 바꾼 값 |
|---|---|---|
| A `PathAlignCritic.offset_from_furthest` | 20 | 11 |
| B `open_loop` | false | true |
| C `temperature` | 0.3 | 0.1 |
| D `PathFollowCritic.cost_weight` | 5.0 | 10.0 |

| 단계 | 묶음 | 상황 | 블록 | 횟수 |
|---|---|---|---|---|
| 조정 | 8개 | T2 상자, T3 좁은 문, G4 틈 60 cm | 4000~4003 | 96회 |
| 확인 | base와 가장 좋은 것 | T1~T4, G4 | 5000~5009 | 100회 |

확인은 조정 때 쓰지 않은 새 조건으로 한다. 조정 결과를 그대로 믿으면 운 좋은 것을 고르게 된다.

## 4. 어떻게 고르나
1. 충돌이 한 번이라도 있으면 뺀다.
2. 도착 횟수가 많은 것.
3. 최소 거리 중앙값이 base보다 3 cm 넘게 가까워지거나, 가감속이 0.12 m/s²를 넘으면 뺀다.
4. 남은 것 중 걸린 시간이 짧은 것. 1초 안쪽 차이는 동점으로 보고 회전 흔들림이 작은 것.
- **바꾸는 조건:** 확인 단계에서도 충돌 0회이고 도착이 base보다 적지 않으며, 시간이나 최소 거리가 짝 비교에서 나아져야 한다 (Wilcoxon, p < 0.05). 아니면 base를 그대로 쓴다.

## 5. 쓰는 법
```bash
cd ~/ant_proj/solo_research/experiments/mppi_tuning
/usr/bin/python3 tune.py run base,f_ad G4 4900 1 my_test   # 묶음, 상황, 첫 블록, 블록 수, 결과 이름
/usr/bin/python3 tune.py report my_test                    # 표만 다시 보기
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 read_bag.py --plot result/compare.png result/bags/base_G4_4900 result/bags/f_ad_G4_4900
```
- **직접 조정할 때:** `sets.yaml`에 이름과 바꿀 값을 한 줄 더하고 그 이름으로 돌린다.
- **영상도 함께:** 명령 끝에 `--video`를 붙이면 `result/<결과 이름>_video/`에 rosbag과 같은 이름의 mp4가 남는다. 조정 96회는 영상 없이 rosbag만 있다. 확인 주행과 삼각대 주행(`tripod.py`)은 둘 다 남긴다.
- `result/bags/<묶음>_<상황>_<블록>/`에 rosbag(MCAP), 옆의 `.json`에 그때 쓴 MPPI 값이 있다. git에는 올리지 않는다.
- 같은 이름의 rosbag이 이미 있고 결과가 없으면(중간에 끊김) 지우지 않고 이름을 바꿔 둔다.
- rosbag에서 보는 것: 경로에서 떨어진 거리, 멈춘 시간, **충돌 방지가 속도를 줄인 비율**(MPPI 탓인지 가림), 회전 명령의 떨림

## 실물에 맞춘 재조정 (2026-12-31, 결과를 보기 전에 정함)
첫 실물 주행(0.15 m/s 제한, 1회)에서 방향을 돌리다 경로를 지나쳐 빙빙 돌았다. 원래 시뮬레이션에서 0.15 m/s로 12회 달렸을 때는 이 현상이 **다시 나오지 않았다** (`result/slow.csv`). 그래서 `PathAlign`이 꺼진 것이 원인이라는 설명은 아직 [미확인]이다.

- 환경: `robot_like.py`로 반응을 0.14초 더 늦추고 직진 0.95배, 회전 1.05배. 값은 실물 rosbag에서 잰 것 [측정, 1회]
- 상황: N1 (0.7~1.8 m 가까운 목표, 출발·도착 방향은 무작위), T1 (긴 주행)
- 묶음: 0.3 m/s는 base, shim / 0.15 m/s는 slow, slow_a6, shim_slow
- 고르는 순서: ① 충돌 0회 ② 도착 횟수 ③ 헛돈 각도와 멈춘 시간 ④ 걸린 시간과 최소 거리
- 속도별로 따로 고른다. 같은 조건끼리 짝지어 Wilcoxon p < 0.05일 때만 바꾸고, 아니면 지금 값을 유지한다
- 실행: `NAVFILE=nav2_robot_like.yaml ROBOT_LIKE=$PWD/robot_like.py tune.py run <묶음> <상황> <첫 번호> <횟수> robot`, 집계 `spin.py robot`

### 실물에서 헤맨 까닭으로 찾은 것
1. **유령 장애물** [측정]: 실물 odom의 높이가 4분 동안 14.6 → 21.6 cm로 변했다. local costmap의 `VoxelLayer`(5 cm 층)가 예전 장애물을 지우지 못해, 1번 목표에서는 LiDAR 빛이 90% 지나간 자리에 장애물이 남아 있었다. 같은 rosbag을 두 방식으로 다시 틀면 `VoxelLayer`에만 있는 장애물 덩어리가 지도의 10%에서 나오고 `ObstacleLayer`는 0%였다. 실물 설정을 `ObstacleLayer`로 바꿨다. 실물 주행으로는 아직 확인하지 않았다 [미확인]
2. **늦은 반응** [측정 → 시뮬레이션 확인 중]: 명령 뒤 0.20초. `robot_like.py`로 재현해 견준다
3. **`open_loop: false`와 늦은 odom** [시뮬레이션 확인 중]: MPPI는 매번 odom 속도에서 시작해 가속 한계만큼만 바꾼다. odom이 0.2초 늦으면 회전 명령이 초당 0.1~0.2 rad/s밖에 안 바뀌어(한계 1.5) 경로 방향을 좌우로 지나친다. 공식 README는 이 경우 `open_loop: true`를 권한다

첫 블록(N1 8000)에서 slow_a6와 shim도 75~80초 동안 헛도는 것을 보고 묶음을 바꿨다: 0.3 m/s는 base, open / 0.15 m/s는 slow, slow_open, slow_open_a6, shim_slow_open. 고르는 순서는 그대로다. 결과는 `result/robot2.csv`
