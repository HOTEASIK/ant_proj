# ROS 2 Nav2 (Navigation2) 플러그인 및 모듈 종류 정리

ROS 2 **Nav2(Navigation2)**는 모듈형 아키텍처를 채택하고 있어, 로봇의 기구학적 특성과 주행 환경에 맞춰 **글로벌 플래너(경로 생성)**, **컨트롤러(로컬 추종)**, **스무더(경로 다듬기)**, **복구(Recovery) 플러그인**, **내비게이터(Navigator)**를 선택해 조합할 수 있습니다.

---

## 1. 글로벌 플래너 (Global Planner) 종류
지도(Global Costmap)를 기반으로 출발지에서 목적지까지의 전체 경로를 생성하는 알고리즘입니다.

| 플러그인 이름 | 기반 알고리즘 | 대상 로봇 형태 | 주요 특징 |
| :--- | :--- | :--- | :--- |
| **NavFn Planner** | Dijkstra / A* | 원형(Circular), 차동 구동(Diff-Drive) | 가장 기본적이고 빠르나, 로봇의 회전 반경이나 직사각형 외형을 고려하지 않음 |
| **Smac Planner 2D** | 2D A* (Cost-aware) | 원형, 차동 구동 | 장애물 비용(Cost)을 반영해 안전 거리를 유지하는 부드러운 경로 생성 |
| **Smac Planner Hybrid-A*** | Hybrid-A* (SE2) | **애커만(Ackermann, 차량형)**, 차동 구동 | 최소 회전 반경과 후진 가능 여부를 고려한 기구학적 경로 생성 |
| **Smac Planner Lattice** | State Lattice | **모든 형태** (임의 형상, 전방향 등) | 사전 정의된 모션 프리미티브(Control Set)를 연결해 복잡한 기구학·비대칭 로봇에 최적 |
| **Theta* Planner** | Theta* (Any-angle A*) | 원형, 차동 구동 | 격자(Grid) 각도에 얽매이지 않고 직선에 가까운 최단 경로(Any-angle)를 생성 |

---

## 2. 컨트롤러 (Controller / Local Planner) 종류
생성된 글로벌 경로를 따라가면서 실시간 센서(Local Costmap)로 장애물을 회피하고 속도 명령(`cmd_vel`)을 출력하는 알고리즘입니다.

* **DWB Controller**: 기존 ROS 1의 DWA를 개선한 표준 컨트롤러로, 차동 구동 및 전방향(Holonomic) 로봇에서 범용적으로 사용됩니다.
* **MPPI Controller (Model Predictive Path Integral)**: 샘플링 기반 모델 예측 제어기로, 좁은 통로나 동적 장애물 회피 성능이 뛰어나며 차동·전방향·애커만 모두 지원합니다.
* **Regulated Pure Pursuit (RPP)**: 경로 추종(Pure Pursuit)에 곡률 및 장애물 근접 시 감속 기능을 더한 알고리즘으로, 차량형(Ackermann)이나 물류 로봇(AMR)의 부드러운 주행에 적합합니다.
* **TEB Controller (Timed Elastic Band)**: 시간과 궤적을 동시에 최적화하며, 전진·후진 전환이 잦은 좁은 공간이나 애커만 로봇에서 쓰입니다(서드파티 플러그인).
* **Graceful Controller**: 목표 지점 도달 시 부드러운 감속과 정밀한 각도 정렬(Pose alignment)에 특화되어 있습니다.

---

## 3. 경로 스무더 (Smoother) 종류
플래너가 만든 격자 기반의 꺾인 경로를 로봇이 주행하기 좋게 매끄럽게 다듬어 주는 플러그인입니다.

* **Simple Smoother**: 경로의 각 점 위치를 반복적으로 보정해 곡률을 완만하게 만듭니다.
* **Savitzky-Golay Smoother**: 다항식 피팅을 통해 경로의 급격한 꺾임을 제거합니다.
* **Constrained Smoother**: 장애물 충돌 회피 및 최소 회전 반경 제약 조건을 지키면서 경로를 최적화합니다(비원형·애커만 로봇에 유용).

---

## 4. 복구 동작 (Behaviors / Recovery) 종류
로봇이 경로를 찾지 못하거나 장애물에 갇혔을 때(Stuck) 탈출하기 위해 실행하는 행동 모듈입니다.

* **Spin**: 제자리에서 회전하며 주변 센서 데이터를 갱신하고 탈출 공간을 탐색합니다.
* **BackUp**: 앞쪽 장애물과 거리를 벌리기 위해 일정 거리만큼 직선 후진합니다.
* **DriveOnHeading**: 지정된 방향과 거리만큼 강제로 이동합니다.
* **Wait**: 동적 장애물(사람 등)이 지나가기를 일정 시간 대기합니다.
* **AssistedTeleop**: 자율주행이 막혔을 때 원격 조종 입력을 받아 안전하게 빠져나오도록 돕습니다.

---

## 5. 주행 방식 (Navigator) 종류
Behavior Tree(BT)를 통해 전체 주행 시나리오를 관리하는 상위 모듈입니다.

* **NavigateToPose**: 단일 목표 좌표(Pose)까지 이동하는 기본 내비게이터입니다.
* **NavigateThroughPoses**: 여러 경유지(Waypoints)를 멈추지 않고 연속적으로 통과하며 최종 목적지까지 주행합니다.
