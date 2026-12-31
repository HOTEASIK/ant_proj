# 작업자 추적과 구역 호출 배송

1. **작업자 추적** (이 폴더): 가제보에서 사람이 가려지는 장면을 녹화하고, 웹캠 2대로 작업자를 끝까지 구별하는지 정답과 비교한다. ROS를 쓰지 않으며 로봇을 움직이지 않는다.
2. **구역 호출 배송** (`zone_call/`): 호출한 작업자가 다른 구역으로 가도 그 구역까지 배송하고, 물건을 내린 것을 확인한 뒤 복귀한다.
3. **실물 배송 시험** (`zone_call/real/`): 2를 robot4로 해 보는 프로그램. ★ `live.py run`은 로봇을 움직인다.

## 지금 상태 (2026-12-31)
| 항목 | 상태 |
|---|---|
| 가림 (3차, seed 15~19) | **실패.** 42개 중 2개에서 착각 (`crowd_16`, `low-crowd_16`) |
| 구역 이동, 구역 호출 | 통과 (24/24, 2구역과 4구역 모두 21/21) [시뮬레이션] |
| 물건 내림 확인과 복귀 | 버튼, 범퍼, 보류는 통과 (126개씩, 가짜 로봇). 무응답은 1개만 확인 |
| 실물용 프로그램 | 가제보 점검 1회 통과. **실물에서 배송을 마친 적은 없다** |

자세한 결과는 `보고서.md`(추적)와 `zone_call/설계.md`(배송).

## 파일

| 파일 | 하는 일 |
|---|---|
| `person_tracker.py` | 추적기. 두 웹캠의 사람을 지도에서 합치고 `VISIBLE / OCCLUDED / UNSURE`를 낸다 |
| `scenes.py` | 가림 장면 11개, 구역 이동 장면 6개와 정답. `low-block`처럼 쓰면 아래쪽 방(2번 웹캠)에서 한다 (`room` 제외) |
| `record_sim.py` | 장면을 가제보로 녹화 |
| `evaluate.py` | 검출 → 추적 → 채점, 영상 만들기 |
| `zones.py` | 구역을 옮긴 뒤에도 이어졌는지 채점 |
| `report_stats.py` | 보고서의 숫자 계산 |
| `실험계획서.md`, `보고서.md` | 계획과 판정 기준, 결과 |
| `수정안/crowd_16.patch` | 3차에서 실패한 `crowd_16`의 수정안. **아직 적용하지 않음** |
| `gallery.py` | 모든 녹화를 영상으로 만들고 `results/영상/index.html`에서 골라 보게 한다 |
| `bench.py` | 모델별 검출 시간 |
| `test_*.py` | 단위 시험 142개. `zone_call/`에 134개가 더 있다 (모두 276개) |

### `zone_call/`
| 파일 | 하는 일 |
|---|---|
| `설계.md` | 정한 것, 규칙, 판정 기준, 결과 |
| `call_data.py` | 웹 호출과 DB의 더미, 호출 검사 |
| `people.py` | 추적 결과를 구역 판단에 넣을 형식으로 바꿈 |
| `zone_goal.py` | 어느 구역으로 갈지 정함 |
| `mission.py` | 호출 한 건의 순서 |
| `corners.py` | 구역의 중점에 물체가 있을 때 갈 삼각형의 꼭짓점, 경유점, 징검다리를 정함 |
| `receipt.py` | 물건을 내렸다는 확인 (범퍼 규칙은 `prototype/bump.py`) |
| `mission_node.py` | 위의 것을 `ant_solo`의 `drive` 액션에 잇는 ROS 노드 (시뮬레이션용) |
| `replay.py`, `helper.py`, `foot.py` | 시험에서 웹캠, 사람, 발을 대신함 |
| `zone_eval.py`, `solo_eval.py`, `gz_check.sh`와 `.py` | 시험 1(구역 판단), 시험 2·4(가짜 로봇), 시험 3·5(가제보) |
| `flowchart.py` | 설계 비교 플로우차트를 만듦 |

### `zone_call/real/`
| 파일 | 하는 일 |
|---|---|
| `실물_시험.md` | **현장에서 따라 할 순서와 안전** |
| `live.py` | `check`, `bench`(잠긴 채 제자리), ★ `run`(움직임) |
| `approach.py` | 도착하면 ArUco 인식(담당 b)에 넘기고 결과를 받는 약속. 인식은 하지 않음 |
| `desk.py`, `page.html` | 화면과 터미널의 버튼을 임무에 이음 |
| `places.py`, `위치.yaml`, `ui/` | 적재, 대기, 구역의 자리를 저장하고 확인. 웹의 구역 목록도 읽음 |
| `webcam.py`, `camera.py`, `campeople.py` | 실제 웹캠의 보정, 사람 찾기, 추적 연결. 실제 웹캠으로는 써 보지 못함 |
| `sim_check.sh`와 `.py` | `live.py`를 가제보에서 점검 |

### `zone_call/full_sim/`
전체 순서를 가제보에서 돌려 rosbag과 영상(RViz 포함)을 만든다. 실물용 `live.py run --webcam --aruco --dock`을 그대로 쓰고, 가제보 웹캠의 영상에서 YOLO로 사람을 찾아 추적한다. **가짜는 ArUco의 답, 모션 신호, 적재 확인이다.**
```bash
cd zone_call/full_sim && ./run.sh ~/bags/full_sim/<새 이름>     # 약 6분. 도메인 79. RViz 창을 최소화하지 말 것
```
| 파일 | 하는 일 |
|---|---|
| `run.sh` | 모두 켜고 끔 |
| `director.py` | 배송 두 건을 진행하고 채점. 길에 상자를 놓고, 사람을 걷게 하고, ArUco, 모션, 적재 담당을 대신함 |
| `corner_director.py` | 중점과 꼭짓점에 상자를 놓은 배송 (경우 0~4). `DIRECTOR=corner_director.py ./run.sh <폴더>`, `CASES=3`처럼 고름 |
| `sim_live.py`, `sim_webcam.py`, `gzpy.sh` | `live.py`의 웹캠만 가제보로 바꾸고 상태를 내보냄 |
| `make_world.py`, `make_rviz.py`, `video.py` | 경기장과 보정 파일, RViz 설정, 영상 |

## 플로우차트와 코드
기준: `~/Desktop/작업 정리/2026-12-31_플로우차트_구역호출_설계비교.drawio` (5쪽). `zone_call/flowchart.py`가 만든다. 고칠 때는 이 코드를 고치고 다시 만든다.
코드의 `[플로우차트 N쪽] "칸 이름"` 주석이 가운데 줄 "만든 것"의 그 칸에 해당한다.

| 쪽 | 코드 |
|---|---|
| 1. 호출부터 전달까지 | `call_data.accept` → `ZoneGoal.call` → `Mission.run`, `Mission.go` ↔ `ZoneGoal.update` → `Mission.fail` |
| 2. 웹캠 작업자 추적 | `evaluate.detect` → `person_tracker.observe` → `WorkerTracker._match` → `WorkerTracker._decide` |
| 3. 주고받는 값 | `call_data.py`, `mission_node.py` |
| 4. 물건 내림 확인과 복귀 | `Mission.handover`와 `receipt.py` → `Mission.fail` 또는 `Mission.home` |
| 5. 중점에 물체가 있을 때 | `Corners.blocked` → `Corners.open` → `Mission.around` ↔ `Corners.fix`, `Corners.middle` |

### 지금 코드에 맞춘 것 (2026-12-31)
플로우차트의 "만든 것"과 "다른 점"을 코드에 맞게 고쳤다. 아래는 시험용이라 코드를 그대로 두고 플로우차트에 적은 것이다 (사용자).

| 쪽 | 지금 코드 |
|---|---|
| 1 | 웹캠이 끊기면 마지막 구역을 유지한다. `CCTV_UNKNOWN`은 `mission/state`로 나가지 않는다 |
| 1 | 배터리는 `ant_solo`의 `drive`만 확인한다. 실물용 `live.py`는 확인하지 않는다 |
| 2 | 놓친 뒤에는 닮은 사람과 붙어 있었는지 → 10초가 지났는지 → 다시 나타났는지 순서로 본다 |
| 3 | 웹의 구역 자료는 `x1, y1, x2, y2, area_yaw`다. `places.py ui`가 중점은 정차 위치로, 두 모서리는 `--webcam`의 경계로 쓴다. DB의 최신 맵(`/api/maps/latest`)과 지금 모드의 구역만 받는다 |
| 4 | **화면 버튼이나 `내림`은 5초 없이 바로 출발한다.** 5초와 보류는 범퍼나 모션으로 확인했을 때만이다 |
| 4 | **실패해 멈추면 임무가 끝나고, 짐이 남아 있어도 새 호출을 받는다.** 사람이 먼저 확인해야 한다 |
| 4 | 작업자에게 가거나 짐을 반납하다가 멈춰서 끝나면 `completed_at`이 비어 있다 |

## 실행
```bash
PY=~/YOLO/.venv/bin/python; D=~/.cache/occlusion_sim
PYTHONPATH= $PY -m pytest -q                              # 단위 시험, zone_call/까지 모두 (PYTHONPATH를 비워야 한다)
$PY record_sim.py $D --scenes block --seeds 5             # 녹화
$PY evaluate.py $D --scenes block --seeds 5
$PY gallery.py $D                                          # 모든 영상 + 보기 페이지 (추적 코드가 그대로면 건너뜀)
$PY bench.py $D/room_0 ~/YOLO/yolo26s.pt ~/.cache/occlusion_models/yolo26s.engine
cd zone_call
PYTHONPATH= $PY zone_eval.py --seeds 17,18,19              # 구역 판단
PYTHONPATH= $PY solo_eval.py --seeds 17 --how button       # 가짜 로봇으로 배송 (button, bumper, hold, none)
python3 flowchart.py <저장할 폴더> <파일 이름> <그림용 html 폴더>
```
- `person_tracker.py`, `evaluate.py`, `gallery.py`에 주석을 더해 파일 값이 바뀌었다. 다음에 `gallery.py`를 돌리면 **영상을 모두 다시 만든다.** 동작은 그대로다.
- 가제보 점검(`gz_check.sh`, `real/sim_check.sh`)은 다른 시뮬레이션이 꺼져 있을 때만 한다. 실물은 `zone_call/real/실물_시험.md`를 따른다.

## 사람 수: 3명 기준 (사용자, 2026-12-31)
작업자 1명과 다른 사람 2명이다. 카트는 세지 않는다. seed 0~4는 이 기준 전에 녹화해 `clear, block, room, crate, crowd, decoy, long`의 사람 수가 1, 2, 4명이다. 보기 페이지에는 3명인 녹화만 넣는다. seed 5부터는 모두 3명이다.

> **최신 결과는 `보고서.md`.** 3명 기준의 3차 평가(seed 15~19)에서 구역 이동(24/24)과 구역 호출은 **통과**, 가림은 42개 중 2개에서 착각해 **실패**했다. 아래는 그 전 평가의 기록이며 거의 위쪽 방만 본 것이다.

## 이전 결과 [시뮬레이션 측정, 2026-12-31, seed 3·4]
seed 3, 4는 코드를 고정한 뒤 한 번만 평가했다. 기준은 웹캠마다 따로 도는 ByteTrack이다. 전체 값은 `results/최종_seed3,4.json`.

| 22개 녹화 | 지도 추적기 | 기준 |
|---|---|---|
| 착각한 녹화 | **1** (`block_4`) | 3 (`block_4`, `crate_4`, `crowd_3`) |
| 다른 사람을 따라간 시간 | 1.3초 | 12.7초 |
| 완전히 가려진 뒤 다시 찾음 | 6 / 6 | 2 / 6 |
| 맞힌 시간 평균 | 83.9% | 71.0% |

- 착각: 1.0 m 넘게 틀리거나 다른 사람에게 붙은 채 1초 이상.
- "다시 찾음"에서 `long` 2개는 뺐다. 지도 추적기에만 21초에 표식 확인을 흉내 내 주었기 때문이다.

### 1차 평가 (seed 1, 2)
당시 채점은 "1 m 넘게 틀림"만 세어 착각 0회였지만, `block_2`에서 7.0초 동안 0.7 m 옆의 행인을 따라갔다. 채점 기준을 넓히고 추적기를 고친 뒤 seed 3, 4로 다시 평가했다. 1차 값은 `results/1차_seed1,2.json`.

## 남은 문제와 고친 문제
1. **`block_4` (고침. 2차와 3차의 새 녹화에서 `block`은 착각 없음)**: 행인이 비킬 때 행인의 상자를 작업자에게 잘못 붙였고, 그 틀린 위치를 기준으로 "발이 가려졌다"고 판단해 바로잡지 못했다. 다른 사람의 것이던 상자는 빼앗지 않게 하고, 직전에 발을 봤을 때만 "뒤로 튀었다"를 믿게 했다. 이미 본 녹화 55개에서는 착각 0개지만, 고칠 때 본 자료라 성능의 증거는 아니다.
   - 위 결과표는 고치기 전 코드의 것이다. 작업자가 위쪽 방에 있던 시간이 약 96%라 사실상 1번 웹캠의 결과다.
2. **닮은 옷·여러 명**: `similar_3, 4`는 약 10초, `crowd_4`는 22초 동안 "확인 필요"에 머문다. 틀린 위치를 내지는 않지만 표식 확인 없이는 못 쓴다.
3. 지금 남은 실패(`crowd_16`, `low-crowd_16`)와 고칠 방법은 `보고서.md` 3차 평가 3절.

## 한계
사람이 걷는 동작 없이 미끄러진다. 옷은 단색이고 렌즈 왜곡과 보정 오차가 없다. 실물 웹캠 결과가 아니다.
실시간 웹캠 입력은 `zone_call/real/`에 있지만 실제 웹캠으로는 써 보지 못했다. `cctv/zone_people`은 시뮬레이션용 `mission_node.py`가 1 Hz로 위치만 보낸다. 웹 화면, DB, 적재, 표식(ArUco) 확인은 더미이거나 사람이 누른다.
