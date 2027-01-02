# 단독 주행 기술 조사 (solo_research)

2026-12-30에 바탕화면의 `단독주행_기술조사`를 `ant_proj` 안으로 옮기고 폴더 이름을 영어로 바꿨다. 파일 이름은 그대로다.
실제 주행 코드는 여기가 아니라 `../src/ant_solo/`에 있다 (`../README.md`). 실물을 달린 MPPI 주행도 2027-01-02에 `../src/ant_solo/mppi/`로 옮겼다.

TurtleBot 4 **한 대**가 자재를 싣고 작업자 근처까지 가고, 충전 위치로 돌아오는 주행을 맡는다.
기준 문서는 ANT_PROJECT BRD v1.3 (ANT-BRD-001)이다. 군집 주행과 2대 간 협력은 다루지 않는다.

## 처음이라면
1. `docs/flowcharts/단독주행_플로우차트.drawio`: 내 작업의 전체 순서
2. `docs/research/01_자율주행.md`: 무엇을 왜 골랐는지, 진행 상황
3. `experiments/실험계획서.md`: 다음에 할 실험

## 핵심 내용이 있는 곳
찾는 것에 맞는 파일부터 연다. 링크는 이 파일 기준이다.

### 알고 싶은 것
| 질문 | 볼 곳 |
|---|---|
| 로봇이 실제로 어떻게 달리나 | [코드와 실물 주행 비교 플로우차트](../docs/2027-01-02_플로우차트_코드와실물비교.html) (MPPI, robot4) |
| 실물로 달리려면 | [`../README.md`](../README.md)의 "MPPI 실물 주행", 순서와 안전은 [실물_비교시험.md](experiments/mppi_tuning/real/실물_비교시험.md) |
| 실물 결과는 얼마나 좋은가 | [최적화_변수와_지표.md](experiments/mppi_tuning/real/최적화_변수와_지표.md) 1절 (기준 주행 3회) |
| 다음에 어떤 값을 바꾸나 | 같은 파일 3절 |
| 왜 MPPI인가 | [01_자율주행.md](docs/research/01_자율주행.md) 4절 |
| 왜 NavFn(Dijkstra)인가 | [planner.md](experiments/nav2_plugins/result/planner.md) |
| MPPI 값은 어떻게 골랐나 | [mppi_tuning/README.md](experiments/mppi_tuning/README.md), 고르는 규칙은 [고르는_기준.md](experiments/mppi_tuning/고르는_기준.md) |
| 위치 추정 값은 왜 0.10 m / 0.10 rad인가 | [real_replay/README.md](experiments/localization/real_replay/README.md) |
| 명령이 어디서 늦어지나 | [latency/README.md](experiments/latency/README.md) |
| 작업자를 웹캠으로 어떻게 찾나 | [08_웹캠_작업자추적.md](docs/research/08_웹캠_작업자추적.md), 코드는 [occlusion_sim/README.md](experiments/cctv_tracking/occlusion_sim/README.md) |
| 팀에 확인할 것 | [확인할_부분.md](docs/확인할_부분.md), [자료_안내.md](docs/자료_안내.md) |

### 핵심 코드
모두 파일 안에 한국어 주석이 있다. 위에서부터 읽으면 흐름을 따라간다.

| 하는 일 | 파일 |
|---|---|
| **실물 주행** (로봇을 움직인다) | `../src/ant_solo/mppi/drive.py`, 설정은 같은 폴더의 `nav2_mppi.yaml` |
| 정지 잠금 | `../src/ant_solo/ant_solo/safety_lock.py` |
| Controller 비교: 한 번 달리고 재기 → 판정 | `experiments/nav2_plugins/session.py` → `analyze.py` |
| Planner 비교 | `experiments/nav2_plugins/planner_bench.py`, 후보와 값은 `make_params.py` |
| MPPI 조정: 달리기 → 고르기 → 실물용 파일 만들기 | `experiments/mppi_tuning/tune.py`, `tune_session.py` → `analyze_tuning.py` → `make_profiles.py` |
| 실물 기록에서 지표 뽑기 | `experiments/mppi_tuning/real/metrics.py` (기록마다), `compare_runs.py` (앞뒤 비교) |
| 명령 지연 분석 | `experiments/latency/analyze.py`, 계산은 `latency_core.py` |
| 위치 추정 비교 | `experiments/localization/session.py` (시뮬레이션), `real_replay/ref.py` → `replay.py` (실물 기록) |
| 지도를 DB에서 꺼내 위치 잡기 | `driving/map_db.py` → `map_loader.py` → `match_node.py` |
| 작업자 추적과 배송 순서 | `experiments/cctv_tracking/occlusion_sim/person_tracker.py`, `zone_call/mission.py` |

★ `experiments/nav2_plugins/session.py`의 줄을 고치면 이 파일을 읽어 일부만 바꿔 쓰는 `*_session.py`도 확인한다. 안 맞으면 실행할 때 바로 멈춘다.

## 폴더
```text
solo_research/
├─ README.md, CLAUDE.md    소개 / Claude 작업 규칙
├─ COLCON_IGNORE           ant_proj를 빌드할 때 이 폴더를 건너뛰게 함
├─ docs/
│  ├─ 자료_안내.md         담당별 자료 표, 팀에 확인할 것
│  ├─ 확인할_부분.md       b 인식을 합치며 찾은 확인 목록
│  ├─ standards/           기준: 값·통신·시나리오·DB 설명
│  ├─ research/            조사: 기술별 조사와 양식
│  ├─ flowcharts/          플로우차트: drawio, 그림, 설명
│  └─ references/          참고: Nav2 종류 정리, 경기장 그림
├─ driving/                주행: DB 지도 → AMCL → Nav2 실행 코드
├─ experiments/            실험: 계획서, 비교 코드, 결과
│  ├─ nav2_plugins/        Controller 비교. 계획과 실행은 안의 실험계획서.md
│  ├─ mppi_tuning/         MPPI 조정. real/에 실물 시험 문서와 분석 코드
│  ├─ latency/             명령이 늦는 구간 분석
│  └─ localization/        위치 추정 비교. real_replay/는 실물 기록 재생
├─ data/                   데이터: 지도 DB, 표 구조, 기록 스크립트
└─ prototype/              시험판: 작업자·관제 화면 (가상 로봇)
```
문서 안의 경로는 모두 이 폴더 기준이다. `driving/`, `experiments/`, `data/`, `prototype/`은 코드가 서로 상대 경로로 연결돼 있으니 따로 옮기지 않는다.

## 어느 문서를 따르나
내용이 서로 다르면 아래 문서가 기준이고, 고칠 때도 여기부터 고친다.

| 내용 | 기준 문서 |
|---|---|
| 설정값, 상태·이유 이름 | `docs/standards/변수정의.md` |
| 토픽, 서비스, 액션, 웹 API | `docs/standards/인터페이스.md` |
| 상황과 예외 | `docs/standards/시나리오.md` |
| DB 표 구조 | `data/schema.sql` (설명은 `docs/standards/DB_데이터.md`) |
| 실험 조건과 판정 | A는 `experiments/로컬라이제이션_실험계획서.md`, B~D는 `experiments/Nav2_실험계획서.md` |

플로우차트는 이렇게 나뉜다.

| 파일 | 내용 |
|---|---|
| `docs/flowcharts/단독주행_플로우차트.drawio` | 내 작업만 |
| `docs/flowcharts/전체_플로우차트_예시.png` | 모든 담당과 화면, DB, 로봇, 웹캠까지 합친 것 |
| `../docs/2027-01-01_플로우차트_주행기준` (`.drawio`, `.html`) | 입력부터 바퀴까지, 코드 기준. MPPI 파일의 경로는 옮기기 전 것이다 |
| `../docs/2027-01-02_플로우차트_코드와실물비교` (`.drawio`, `.html`) | MPPI 코드에 적힌 순서와 2027-01-02 실물 기록을 단계마다 비교. 코드 위치, 변수의 자료형과 크기, 값을 받는 곳도 있음 |

## 지금 상태 (2027-01-02)
| 항목 | 내용 | 상태 |
|---|---|---|
| 위치 추정 | AMCL + DB 지도 | 유지. 시뮬레이션은 SLAM Toolbox가 더 정확, 실물 확인 뒤 결정. 보정 간격은 실물 기록 재생으로 0.10 m / 0.10 rad로 바꿈 |
| Planner | NavFn (Dijkstra) | 새 지도에서도 비교해 유지 (`experiments/nav2_plugins/result/planner.md`) |
| Controller | DWB | 임시. 시뮬레이션 예선 80회에서 **DWB는 좁은 틈 4회 모두 시간 초과로 탈락**, 본선 360회는 **MPPI 1위**, Graceful 2위, RPP 3위 (셋 다 충돌 0회, 모두 도착). LiDAR로 한 결과라 깊이 카메라로 바꾼 뒤 본선을 다시 해야 결정 |
| 실물 주행 | MPPI, 프로필 `robot` | 2027-01-02에 LiDAR 모드 0.15 m/s로 기준 주행 3회 모두 도착 (평균 64.7초). 좁은 틈 앞에서 멈칫함. `inflation` 0.38은 1회 53.7초로 빨랐지만 1회뿐이라 확정 아님 (`experiments/mppi_tuning/real/최적화_변수와_지표.md`) |
| 속도, 팽창 | 0.30 m/s, 1.00 m | 후보 (실험 D) |
| 장애물 센서 | 깊이 카메라. 정지 중 출발·회전 전 확인만 LiDAR도 사용 | 결정. 깊이 카메라 설정은 `obstacles:=depth`로 있음. **실물은 아직 LiDAR 모드(기본)로만 달림** |
| 정지 잠금 | `cmd_vel` 바로 앞에서 막는 노드 | `../src/ant_solo/ant_solo/safety_lock.py`. 실물 주행에서 **PC에서** 켜서 씀 (`lock:=true`). 라즈베리 파이에서는 안 켜 봄. 달리는 중 Ctrl+C 정지는 확인 전 |
| 작업자 접근 (b) | `follow_and_verify` 액션, 속도는 `cmd_vel_nav`로 | 이름과 동작은 b와 맞춤. 박스 높이의 실제 거리는 b가 실물로 측정 |

## 다음 할 일
1. `obstacle_cloud`는 c가 만든다. MPPI의 깊이 카메라 설정(`mppi.launch.py obstacles:=depth`)은 만들었다. robot4 보정(`depth_offset`, `focal_scale`)을 확인한 뒤 실물로 달린다.
2. 달리는 중 정지를 눌러 멈추는지 실물로 확인한다. 잠금을 라즈베리 파이에서 돌릴지도 정한다. 그전에는 b의 접근 이동을 실제 로봇에서 시험하지 않는다.
3. 작업 구역과 정차 위치를 정해 DB의 `zone` 표에 넣는다 (지금 비어 있음).
4. 경기장의 폭과 길이를 줄자로 잰다.
5. 실험 C(본선, 가림 단계, 맵별 녹화 끝) → D. 실물에서는 `inflation`부터 값을 정하는 중이다.

## 실행
```bash
# 새 경기장 시뮬레이션 (이 PC 안에서만 통신)
experiments/arena/sim.sh

# 작업자·관제 화면 시험판 (가상 로봇). 주소와 계정은 prototype/README.md
prototype/run.sh

# DB에 있는 지도 목록
python3 driving/map_db.py data/ant.db list
```
실제 로봇의 MPPI 주행은 `../README.md`의 "MPPI 실물 주행"을 본다. `driving/nav2.launch.py`는 처음 만든 실행 파일이다. **로봇이 움직일 수 있으니 주변을 비우고 실행한다.** 위치 추정만 확인하려면 `drive:=false`를 붙인다.
```bash
ros2 launch driving/nav2.launch.py db:=$PWD/data/ant.db namespace:=robot4 drive:=false
```

## 조사 대상
| 번호 | 기술 | 후보 | 시나리오 | 관련 BR | 상태 |
|---|---|---|---|---|---|
| 01 | 자율주행·장애물 회피 | Nav2 | S1–S5 | T04, T09, T12, R16 | 1차 완료, 본 실험 남음 |
| 02 | 위치 추정 (지도는 있는 것을 사용) | AMCL + DB 지도 | S1–S5 | T12 | 시뮬레이션 완료, 실제 로봇 남음 |
| 03 | 작업자 표식 인식 | ArUco + 형광 각반 | S3 | T02, T03, T05 | 담당 a, b |
| 04 | 거리 측정·안전 정지 | OAK-D, 정지 명령 | S1–S5 | T06, T07, R09 | 센서 결정, 구현 남음 |
| 05 | 통신·단절 처리 | ROS 2 DDS, Wi-Fi | S1–S5 | T08 | 대기 |
| 06 | 작업 배정·이력 기록 | SQLite | S1–S5 | T01, T14, T15 | 담당 e, f |
| 07 | 자동 도킹·충전 | TurtleBot 4 도킹 | S4 | T13, T14 | 대기 |
| 08 | 웹캠 작업자 추적 | YOLO + 웹캠 3대 + ArUco | S2, S3 | T02, R10 | 1차 조사 완료, 실제 영상 시험 남음 |

S1 배정·이동 / S2 적재 후 운반 / S3 접근·전달 / S4 복귀·충전 / S5 새벽 운송

## 작업 규칙
- **라즈베리 파이의 부하를 최대한 줄인다.** 계산은 PC, 영상 압축은 카메라가 맡는다.
- **라즈베리 파이와 오가는 통신에는 사용자 지정 인터페이스를 쓰지 않는다.** 표준 형식만 쓴다 (`docs/standards/인터페이스.md` 5절).
- 새 기술은 `docs/research/00_조사_템플릿.md`를 복사해 시작하고, "왜 들어갔나"부터 채운다.
- 공식 문서, 측정, 계산, 추정을 구분해 적는다.
- 우열을 가릴 수 없으면 `experiments/실험계획서.md`에 실험을 추가한다.
