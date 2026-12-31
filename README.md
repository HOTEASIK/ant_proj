# ant_proj

AMR 1대의 단독 주행. [`로직 요약.drawio`](<solo_research/docs/flowcharts/로직 요약.drawio>)의 **AMR(단독)** 쪽을 도면의 스크립트 구성대로 만들었다.
시뮬레이션까지만 확인했다. **실제 로봇에서는 아직 켜 본 적이 없다.**

## 폴더
| 폴더 | 내용 |
|---|---|
| `src/ant_solo/` | 단독 주행 코드, 실행 파일, 시뮬레이션 점검, 시험 |
| `src/ant_interfaces/` | PC 안에서만 쓰는 메시지, 서비스, 액션 |
| `maps/` | SLAM으로 만든 지도 (2026-12-30) |
| `solo_research/` | 조사, 기준 문서, 도면, 실험 기록. 소개는 [`solo_research/README.md`](solo_research/README.md) |

`solo_research/`에는 `COLCON_IGNORE`가 있어 빌드하지 않는다. 코드를 처음 읽는다면 `drive_logic.py`부터 본다.

## 파일과 도면
| 도면 | 파일 (`src/ant_solo/ant_solo/`) | 하는 일 |
|---|---|---|
| 스크립트 2. drive.py (A2, A2-1) | `drive.py`, 순서는 `drive_logic.py` | 경로 받기, 회피, 막힘, 안전지대로 돌아가기, 고립 |
| 스크립트 3. nav2.launch.py (A3) | `../launch/nav2.launch.py` | 지도, AMCL, 속도 제한, 충돌 방지, 아래 노드 켜기 |
| 스크립트 3. tracker | `tracker.py`, 계산은 `tracker_core.py` | TIMESTAMP 추종 → `cmd_vel_nav` |
| 정지 잠금 노드 | `safety_lock.py` | `cmd_vel`을 보내는 유일한 노드. 라즈베리 파이용, 표준 형식만 씀 |
| 스크립트 4. safety_watch.py (A4) | `safety_watch.py`, 순서는 `safety_logic.py` | 정지, 위치 상실, 재개 승인, 제한 시간, 배터리, 취소 |
| 공통 1, 2, 3, 4, 5, 8, 9 | `depart_check`, `undock`, `dock`, `localize_check`, `wait_clear`, `report_stop`, `cancel_goals` | 도면의 공통 부품 |
| 장애물 분류 | `obstacle.py` | 점 → 묶음 → 속도, 남은 틈 |
| (관제의 대역) | `solo_planner.py`, 계산은 `path_core.py` | 관제 `fleet_planner.py`가 생길 때까지 경로를 만듦 |
| 지도, 일치율 | `map_db`, `map_loader`, `match_node` | `solo_research/driving/`과 같은 동작 (읽기 쉽게 다시 씀) |

값은 모두 `params.py`에 있다. 문서에 없어 새로 정한 값에는 `제안`이라고 적었다.

## 실행
```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash

# 계산과 순서 시험 (ROS 통신 없음, 약 2초)
PYTHONPATH=$PWD/src/ant_solo:$PWD/src/ant_solo/test:$PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q src/ant_solo/test

# 시뮬레이션 (도메인 79, 이 PC 안에서만 통신). ~/claude/arena_world와 solo_research/가 필요하다
src/ant_solo/sim/sim.sh                                      # 터미널 1. "SIM: 준비됨"까지 기다림
src/ant_solo/sim/sim.sh env /usr/bin/python3 check.py        # 터미널 2. 전체 점검
```

## 다른 파트와 만나는 곳
| 이름 | 형식 | 상대 |
|---|---|---|
| `drive` 액션 | `Drive` [제안] | 임무 노드가 부름 |
| `fleet/plan_request`, `fleet/ack`, `fleet/progress` → / `fleet/plan`, `fleet/hold` ← | `Fleet…` [제안], `Bool` | 관제 |
| `obstacle_cloud` ← | `PointCloud2` | 깊이 카메라 → 점 (c 맵 담당, `ant_obstacle_cloud`). **1초 끊기면 멈춘다** |
| `obstacle_clear_cloud` ← | `PointCloud2` | 같은 노드. 코스트맵이 치운 물체를 지울 때만 쓴다. 장애물로 읽으면 안 된다 |
| `safety/heartbeat` ← | `Header`, 5 Hz | 임무 노드. 1.5초 끊기면 잠긴다 |
| `mission/resume`, `mission/cancel` | `ant_interfaces` | 웹 서버 |
| `safety/event` → | `String` [제안] | 임무 노드, 관제 |

## 도면과 다르게 한 것
- **장애물 옆을 지날 때 잠깐 멈추고 경로를 새로 받는다.** 도면은 달리면서 판단한다고 했지만 "아직 모르는 것"에도 들어 있어 안전한 쪽으로 했다.
- `local_costmap`, `behavior_server`를 켜지 않는다. 장애물은 점에서 바로 계산하고, 기다리기와 돌기는 `drive.py`와 경로가 맡는다.
- 경로는 꺾이는 점마다 멈춰서 돈다. 부드러운 곡선보다 느리지만 따라가기 쉽다.
- 낮은 물체 찾기 [후보]는 값(`low_height_max`, `scan_match_dist`)이 미정이라 만들지 않았다.
- `rotate_clear_m` 0.30 m, `dock_retry_max` 3회는 문서에서 미정인 값이다. 시작값으로 넣었으니 정해야 한다.

## Controller 비교 실험 (진행 중)
Nav2 기본 Controller 5가지를 Gazebo에서 비교한다. 계획, 실행, 결과는 `solo_research/experiments/nav2_plugins/`에 있다.

| 단계 | 상태 (2026-12-31) |
|---|---|
| 예선 80회 | 끝. 충돌 0회. MPPI, RPP, Graceful 통과. DWB와 Rotation Shim + DWB는 좁은 틈에서 탈락 |
| 맵별 주행과 녹화 | 끝. 맵 5개, 방식 5개, 200회. 성공은 방식마다 40회 중 RPP 39, Graceful 39, Rotation Shim + DWB 37, DWB 36, MPPI 34 (MPPI는 충전독 충돌 1회) |
| 본선 360회 | 끝. 세 방식 모두 120회 도착, 충돌 0회. 정한 순위 규칙으로 1위 MPPI, 2위 Graceful, 3위 RPP |
| 가림 단계 180회 (가는 길을 막는 정도) | 끝. 틈 0.75 m까지는 셋 다 10/10. 0.60 m에서 MPPI 9, Graceful 7, RPP 3. 0.45 m는 거의 못 지나가고 MPPI가 1회 충돌 |

모두 시뮬레이션 결과이고 LiDAR로 했다. 깊이 카메라로 바꾼 뒤 다시 확인해야 한다. 영상(`*.mp4`)은 커서 git에 올리지 않는다.
