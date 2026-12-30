# ROS 2 Nav2 및 로컬라이제이션(Localization) 종류 총정리

ROS 2 자율주행 시스템은 현재 위치를 파악하는 **로컬라이제이션(Localization)** 계층과, 이를 바탕으로 경로를 계획하고 주행하는 **Nav2(Navigation2)** 계층으로 구성됩니다. 각 계층별로 로봇의 기구학적 특성과 환경에 맞춰 다양한 알고리즘과 플러그인을 선택해 조합할 수 있습니다.

---

## Part 1. 로컬라이제이션 (Localization) 종류

로컬라이제이션은 로봇의 현재 위치를 추정하여 **`map → odom` 또는 `odom → base_link` 좌표 변환(TF)을 제공**하는 역할을 하며, 크게 **기존 지도 기반**, **SLAM 동시 추정**, **센서 융합** 방식으로 나뉩니다.

### 1. 2D 기존 지도(Static Map) 기반 로컬라이제이션
미리 작성된 2D 격자 지도(`.pgm`, `.yaml` 또는 직렬화 그래프) 위에서 라이다(`LaserScan`) 데이터를 대조해 위치를 찾는 방식입니다.

| 패키지 / 알고리즘 | 핵심 원리 | 주요 특징 및 장단점 |
| :--- | :--- | :--- |
| **AMCL (`nav2_amcl`)** | 파티클 필터 (Adaptive Monte Carlo Localization) | Nav2의 기본 표준 패키지로 가볍고 범용적이나, 반복적인 복도(Featureless) 환경에서는 위치가 튈 수 있음 |
| **SLAM Toolbox (Localization 모드)** | 포즈 그래프 최적화 (Pose-Graph) | 직렬화된 지도(`.posegraph`)를 불러와 스캔 매칭으로 위치를 추정하며, AMCL보다 초기 위치 수렴과 대칭 환경 강건성이 우수함 |
| **Cartographer (Pure Localization)** | 서브맵(Submap) 기반 스캔 매칭 및 루프 클로저 | 연산량이 높지만 정밀도가 뛰어나며, 대규모 실내 공간에서도 오차 누적이 적음 |

### 2. SLAM 기반 (지도 작성 + 위치 추정 동시 수행)
사전 지도 없이 실시간으로 지도를 그리면서 동시에 자신의 위치를 추적(`map → odom` 발행)하는 방식입니다.

* **SLAM Toolbox (`online_async` / `online_sync`)**: 2D 라이다 기반 포즈 그래프 SLAM으로, ROS 2에서 가장 널리 쓰이며 가볍고 안정적입니다.
* **Cartographer ROS**: 다중 센서(LiDAR + IMU + Odometry) 융합과 실시간 루프 클로저가 강력한 2D/3D SLAM 패키지입니다.
* **RTAB-Map**: RGB-D 카메라, 스테레오 카메라, 3D 라이다를 결합한 Visual/LiDAR SLAM으로 3D 포인트 클라우드 지도를 구축합니다.
* **LIO-SAM / FAST-LIO2**: 3D 라이다와 고주파 IMU를 결합(LiDAR-Inertial Odometry)하여 실외나 3D 지형에서 고정밀 위치 추정을 수행합니다.

### 3. 센서 융합 및 로컬 오도메트리 (`odom → base_link` 및 실외 GPS)
단기적인 상대 이동량(`odom → base_link`)을 정밀하게 계산하거나, 실외 환경에서 전역 좌표를 결합할 때 사용합니다.

* **`robot_localization` (EKF / UKF)**: 확장 칼만 필터(EKF) 또는 무향 칼만 필터(UKF)를 이용해 휠 엔코더, IMU, Visual Odometry, GPS 등 여러 센서 데이터를 융합합니다.
  * **로컬 EKF (`odom` 프레임)**: 휠 오도메트리 + IMU를 융합해 부드러운 `odom → base_link` 변환을 생성합니다.
  * **글로벌 EKF (`map` 프레임)**: 위 데이터에 GPS(`navsat_transform_node`)를 결합해 실외 `map → odom` 변환을 생성합니다.
* **Visual Odometry (VSLAM / VIO)**: 카메라 영상의 특징점 추적을 통해 위치를 추정합니다(예: `Isaac ROS Visual SLAM`, `ORB-SLAM3`, `VINS-Fusion`). 휠 슬립(미끄러짐)이 심한 비포장·비정형 환경에서 휠 오도메트리를 보완합니다.

### 4. 환경별 로컬라이제이션 추천 조합
* **일반 실내 (평탄한 바닥, 기존 2D 지도 보유)**: `robot_localization`(휠+IMU) + `nav2_amcl` 또는 `slam_toolbox (localization)`
* **실내외 복합 / 비정형·3D 지형 (바퀴 미끄러짐 존재)**: `FAST-LIO2` 또는 `Isaac ROS Visual SLAM` + `robot_localization`
* **개방된 실외 (하늘이 트인 환경)**: `robot_localization`(듀얼 EKF + `navsat_transform_node`로 RTK-GPS 융합)

---

## Part 2. Nav2 (Navigation2) 플러그인 및 모듈 종류

로컬라이제이션으로 확보된 위치 정보를 바탕으로, 전역 경로 생성부터 지역 장애물 회피, 예외 상황 복구까지 담당하는 모듈입니다.

### 1. 글로벌 플래너 (Global Planner) 종류
지도(Global Costmap)를 기반으로 출발지에서 목적지까지의 전체 경로를 생성하는 알고리즘입니다.

| 플러그인 이름 | 기반 알고리즘 | 대상 로봇 형태 | 주요 특징 |
| :--- | :--- | :--- | :--- |
| **NavFn Planner** | Dijkstra / A* | 원형(Circular), 차동 구동(Diff-Drive) | 가장 기본적이고 빠르나, 로봇의 회전 반경이나 직사각형 외형을 고려하지 않음 |
| **Smac Planner 2D** | 2D A* (Cost-aware) | 원형, 차동 구동 | 장애물 비용(Cost)을 반영해 안전 거리를 유지하는 부드러운 경로 생성 |
| **Smac Planner Hybrid-A*** | Hybrid-A* (SE2) | **애커만(Ackermann, 차량형)**, 차동 구동 | 최소 회전 반경과 후진 가능 여부를 고려한 기구학적 경로 생성 |
| **Smac Planner Lattice** | State Lattice | **모든 형태** (임의 형상, 전방향 등) | 사전 정의된 모션 프리미티브(Control Set)를 연결해 복잡한 기구학·비대칭 로봇에 최적 |
| **Theta* Planner** | Theta* (Any-angle A*) | 원형, 차동 구동 | 격자(Grid) 각도에 얽매이지 않고 직선에 가까운 최단 경로(Any-angle)를 생성 |

### 2. 컨트롤러 (Controller / Local Planner) 종류
생성된 글로벌 경로를 따라가면서 실시간 센서(Local Costmap)로 장애물을 회피하고 속도 명령(`cmd_vel`)을 출력하는 알고리즘입니다.

* **DWB Controller**: 기존 ROS 1의 DWA를 개선한 표준 컨트롤러로, 차동 구동 및 전방향(Holonomic) 로봇에서 범용적으로 사용됩니다.
* **MPPI Controller (Model Predictive Path Integral)**: 샘플링 기반 모델 예측 제어기로, 좁은 통로나 동적 장애물 회피 성능이 뛰어나며 차동·전방향·애커만 모두 지원합니다.
* **Regulated Pure Pursuit (RPP)**: 경로 추종(Pure Pursuit)에 곡률 및 장애물 근접 시 감속 기능을 더한 알고리즘으로, 차량형(Ackermann)이나 물류 로봇(AMR)의 부드러운 주행에 적합합니다.
* **TEB Controller (Timed Elastic Band)**: 시간과 궤적을 동시에 최적화하며, 전진·후진 전환이 잦은 좁은 공간이나 애커만 로봇에서 쓰입니다(서드파티 플러그인).
* **Graceful Controller**: 목표 지점 도달 시 부드러운 감속과 정밀한 각도 정렬(Pose alignment)에 특화되어 있습니다.

### 3. 경로 스무더 (Smoother) 종류
플래너가 만든 격자 기반의 꺾인 경로를 로봇이 주행하기 좋게 매끄럽게 다듬어 주는 플러그인입니다.

* **Simple Smoother**: 경로의 각 점 위치를 반복적으로 보정해 곡률을 완만하게 만듭니다.
* **Savitzky-Golay Smoother**: 다항식 피팅을 통해 경로의 급격한 꺾임을 제거합니다.
* **Constrained Smoother**: 장애물 충돌 회피 및 최소 회전 반경 제약 조건을 지키면서 경로를 최적화합니다(비원형·애커만 로봇에 유용).

### 4. 복구 동작 (Behaviors / Recovery) 종류
로봇이 경로를 찾지 못하거나 장애물에 갇혔을 때(Stuck) 탈출하기 위해 실행하는 행동 모듈입니다.

* **Spin**: 제자리에서 회전하며 주변 센서 데이터를 갱신하고 탈출 공간을 탐색합니다.
* **BackUp**: 앞쪽 장애물과 거리를 벌리기 위해 일정 거리만큼 직선 후진합니다.
* **DriveOnHeading**: 지정된 방향과 거리만큼 강제로 이동합니다.
* **Wait**: 동적 장애물(사람 등)이 지나가기를 일정 시간 대기합니다.
* **AssistedTeleop**: 자율주행이 막혔을 때 원격 조종 입력을 받아 안전하게 빠져나오도록 돕습니다.

### 5. 주행 방식 (Navigator) 종류
Behavior Tree(BT)를 통해 전체 주행 시나리오를 관리하는 상위 모듈입니다.

* **NavigateToPose**: 단일 목표 좌표(Pose)까지 이동하는 기본 내비게이터입니다.
* **NavigateThroughPoses**: 여러 경유지(Waypoints)를 멈추지 않고 연속적으로 통과하며 최종 목적지까지 주행합니다.
