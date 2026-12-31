ㅌ# 건설현장 AMR 시스템 노드 아키텍처 (ROS 2 Jazzy · 4-PC 구조)

최신 노드 구성도(`construction_amr_node_stack-v4.xml`)를 기준으로, **4-PC 물리 분리**, **단독 이동 전환(`track_node`·`carry_node` 제거)**, **터틀봇 4 순정 유지**, **기동 시 1회 HTTP 지도 로드**, **공통 FastDDS 인프라 버스**를 반영한 최종 노드 설계 문서입니다.

---

## 1. 전체 장비 및 역할 요약

| 구분 | 장비 | 담당 역할 | 핵심 원칙 |
|---|---|---|---|
| **웹 · DB** | **PC3** | Web UI, FastAPI 관제 서버, MongoDB | ROS 2 미설치, DB 단일 쓰기 주체, 유선 LAN으로 PC4와 WebSocket 연동 |
| **중앙 ROS · 비전** | **PC4** | 군집 경로 계획, 현장 웹캠 인식, `rosbridge_server`, Discovery/NTP 인프라 | 웹 부하와 ROS·YOLO 연산 완전 격리 |
| **AMR 전담** | **PC1 · PC2** | `/robot4`(PC1) · `/robot5`(PC2) 임무·주행·비전·Nav2·안전 제어 | 동일 구성 1벌씩 독립 실행, PC1 장애 시 PC2 독립 생존 및 임무 인계(B5) |
| **엣지 하드웨어** | **터틀봇 4 (2대)** | Create 3 · LiDAR · OAK-D 기본 드라이버 | **순정 상태 유지** (커스텀 코드 미설치), 통신 단절 시 기본 Watchdog 정지 |
| **엣지 하드웨어** | **웹캠 RPi (3대)** | 현장 웹캠 영상 송출 (`CompressedImage`) | 터틀봇 제어망과 **Wi-Fi 분리망** 구성, MJPEG 5 Hz `BEST_EFFORT` |

---

## 2. 장비별 노드 구성

### 2.1 PC3 — 웹 · DB 전용 (ROS 미설치)
* **Web UI:** 작업자 · 적재 담당 · 관제 · 관리자용 웹 화면
* **FastAPI 관제 서버 (`:8000`):**
  * 호출 검증, 재고 차감, 지도 파일 제공 API (`GET /api/map`)
  * 작업 배정(B1) 및 고장 인계(B5) 판단
  * **rosbridge Client 내장:** PC4의 `rosbridge_server`와 WebSocket(JSON)으로 저주파 명령 하달 및 상태 요약 수신
  * 실시간 위치/상태는 메모리 캐시 후 `WS /ws/state`로 대시보드 푸시
* **MongoDB (`turtle_delivery`):**
  * 9개 컬렉션 관리 및 시스템 내 **단일 쓰기 주체**
  * `map_list` 컬렉션에 현장 지도(`.yaml` + `.pgm`) 저장

### 2.2 PC4 — 중앙 ROS 2 · 군집 · 웹캠 인식
* **`fleet_planner`:** A* + TIMESTAMP 기반 군집 경로 계산 및 양보(B2), 두 AMR 실시간 감시 및 동시 정지(B4)
* **`webcam_node`:** 현장 웹캠 3대 영상 수신 → YOLO26s 사람 검출 + 호모그래피 바닥 좌표 변환 + ByteTrack 추적 → 구역별 인원 토픽(`cctv/zone_people`) 발행
* **`rosbridge_server`:** WebSocket(JSON) ↔ ROS 2 토픽/서비스 변환 게이트웨이

### 2.3 PC1 (`/robot4`) · PC2 (`/robot5`) — AMR 전담 PC
두 PC는 동일한 노드 구성을 네임스페이스(`/robot4`, `/robot5`)만 분리하여 각각 독립 실행합니다.

* **`mission_node` (임무 · 단독 주행 · 안전 감시 통합):**
  * 호출~적재~전달~복귀 전체 시퀀스 관리 및 62 Hz 앞 범퍼(`hazard_detection`) 더블탭 감지
  * 단독 주행 제어 (Nav2 경로 요청, 장애물 회피, 막힘·복귀 처리)
  * 저전력, 위치 상실, 임무 취소/재개 감시
* **`marker_node` · `amr_aruco_tracker_node` (비전 인식):**
  * 작업자 각반 YOLO Pose 추종 및 ArUco 마커 판독을 통한 호출자 본인 확인
* **`nav2` · `map_loader` · `map_server` (자율주행 스택):**
  * `map_loader`: 기동 시 PC3 `GET /api/map`에서 `.yaml` + `.pgm`을 **1회 HTTP 다운로드**하여 로컬 `map_server`에 로드 (지도 교체 시 `load_map` 서비스로 리로드)
  * `nav2`: AMCL, `match_node`, `depth_to_cloud`, Costmap, `tracker`, Smoother, Collision Monitor
* **`stop_lock_node` (최종 안전 게이트 · 독립 노드):**
  * `mission_node` 장애와 무관하게 동작하는 독립 프로세스
  * 각 로봇의 유일한 `cmd_vel` (`/robot4/cmd_vel`, `/robot5/cmd_vel`, 20 Hz) 발행자
  * 비상 정지 잠금 및 진행 중인 Create 3 `dock`/`undock` 액션 취소 처리

### 2.4 공통 인프라 버스 (실행 위치: PC4)
노드가 아닌 **전체 ROS 2 장비(PC4 · PC1 · PC2 · 터틀봇 4 · 웹캠 RPi)를 묶는 통신·시간 인프라**입니다.

* **FastDDS Discovery Server (`PC4 :11811`):** Wi-Fi 멀티캐스트 탐색 폭주를 차단하고 유니캐스트로 노드/토픽 매칭만 중계. 매칭 완료 후 실제 토픽 데이터는 기기 간 **직접(P2P)** 전송
* **chrony NTP 마스터 (`PC4`):** 모든 장비의 시계를 동기화하여 `fleet_planner`의 TIMESTAMP 기반 교차 주행 오차 방지

### 2.5 엣지 하드웨어
* **현장 웹캠 RPi 3대 (Wi-Fi 분리망):**
  * `v4l2_camera` / `usb_cam` 노드로 하드웨어 MJPEG 스트림(`1280×720`, 5 Hz)을 `CompressedImage` (`BEST_EFFORT`, `KEEP_LAST(1)`)로 `cctv/image_raw/compressed` 발행
* **터틀봇 4-1 (`/robot4`) · 터틀봇 4-2 (`/robot5`) (순정 유지):**
  * Create 3, LiDAR, OAK-D 기본 드라이버만 실행 (`ROS_DISCOVERY_SERVER=<PC4_IP>:11811` 설정)
  * PC1·PC2 장애나 통신 단절 시 Create 3 기본 `cmd_vel` Watchdog으로 자동 정지

---

## 3. 주요 데이터 및 제어 흐름

1. **지도 로드 (기동 시 1회):** `PC1·PC2 map_loader` → HTTP `GET /api/map` (`PC3`) → 로컬 `map_server` 로드
2. **작업 호출 및 관제:** `Web UI` ↔ `PC3 FastAPI` ↔ (유선 LAN WebSocket JSON) ↔ `PC4 rosbridge_server` ↔ `PC4 fleet_planner` / `PC1·PC2 mission_node`
3. **현장 작업자 추적:** `웹캠 RPi 3대` → `CompressedImage (5 Hz)` → `PC4 webcam_node` → `cctv/zone_people` → `PC1·PC2 mission_node` & `PC3 관제`
4. **로봇 주행 및 안전 정지:** `PC1·PC2 nav2 / marker_node` → `Collision Monitor` → `stop_lock_node` → `/robot4(5)/cmd_vel (20 Hz)` → `터틀봇 4`

---

## 4. 권장 기동 순서

1. **PC4 인프라:** `FastDDS Discovery Server (:11811)` 및 `chrony NTP` 기동
2. **PC3 관제:** `MongoDB` → `FastAPI 관제 서버 (:8000)` 기동
3. **엣지 하드웨어:** 터틀봇 4 (2대) 및 웹캠 RPi (3대) 전원 인가 및 Discovery 연결 확인
4. **PC4 중앙 노드:** `rosbridge_server` → `fleet_planner` → `webcam_node` 기동
5. **PC1 · PC2 AMR 노드:** `map_loader`(지도 다운로드) → `nav2` & `map_server` → `stop_lock_node` → `marker_node` · `amr_aruco_tracker_node` → `mission_node` 기동
