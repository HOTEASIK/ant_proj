# DB 데이터 정의

- DB: SQLite, PC에서 실행. 구조의 기준은 `data/schema.sql`이다. 무엇을 왜 저장하는지는 `data/DB와_rosbag.md`에 있다.
- 시각은 UTC 기준 초, 거리 m, 각도 rad, 무게 kg, 배터리 0–1
- **필수**는 비워 둘 수 없다는 뜻이다. 나머지는 해당 시점이 되기 전까지 비어 있다(NULL).

```text
worker 1 ─── N mission
zone   1 ─── N mission
worker N ─── N zone   (assignment: 날짜별 배정)
mission 1 ─── N mission_item N ─── 1 item
map    1 ─── N zone, mission
config 1 ─── N mission 1 ─── N obstacle
                  │ 1 ────── N event
                  └ parent_mission_id → 원래 임무 (반납일 때)
```

## 1. mission: 임무 1건
| 칸 | 형식 | 필수 | 뜻 | 저장 시점 |
|---|---|---|---|---|
| `mission_id` | TEXT | 예 | 임무 번호 (UUID). rosbag 이름과 같음 | 접수 |
| `request_id` | TEXT | | 호출 번호. 겹치면 거부 | 접수 |
| `worker_id` | TEXT | | 호출한 작업자 번호. `worker`에 등록돼 있어야 함 | 접수 |
| `robot_id` | TEXT | 예 | 로봇 번호 | 접수 |
| `kind` | TEXT | 예 | DELIVERY, RETURN, CHARGE, DAWN, TEST | 접수 |
| `parent_mission_id` | TEXT | | 반납이면 원래 임무 번호 | 접수 |
| `config_id` | INTEGER | 예 | 사용한 설정 | 접수 |
| `map_id` | TEXT | 예 | 사용한 지도. `map`에 등록돼 있어야 함 | 접수 |
| `zone_id` | TEXT | | 배정(`assignment`)에서 가져온 구역. 웹캠이 다른 구역에서 찾으면 출발할 때 바꿈 | 접수, 출발 |
| `goal_source` | TEXT | | CCTV (사람 위치), ZONE_STOP (구역 정차 위치) | 적재 후 출발 |
| `goal_x`, `goal_y`, `goal_yaw` | REAL | 예 | 최종 목적지. 접수 때는 구역 정차 위치, 출발할 때 CCTV 위치로 바꿈 | 접수, 출발 |
| `payload_kg` | REAL | | 총무게 = (제품 무게 × 개수)의 합 + 적재함. 0–5만 허용 | 접수, 적재 확인 때 다시 계산 |
| `has_cargo` | INTEGER | 예 | 짐이 실려 있으면 1 (기본 0). 적재 확인 때 1, 수령·내림 확인 때 0 | 적재, 수령, 내림 |
| `requested_at` | REAL | 예 | 호출 시각 | 접수 |
| `started_at` | REAL | | 적재 위치로 출발한 시각 | 출발 |
| `loaded_departed_at` | REAL | | 적재를 마치고 출발한 시각. **BR-T04 시작** | 적재 후 출발 |
| `arrived_at` | REAL | | **호출자의 표식이 확인된** 도착 시각. 못 찾으면 비워 둠. **BR-T04 끝** | 표식 확인 후 |
| `finished_at` | REAL | | 임무가 끝난 시각 | 종료 |
| `result` | TEXT | | SUCCESS, FAILED, CANCELED, ISOLATED. **비어 있으면 진행 중** | 종료 |
| `eta_s` | REAL | | 호출 때 알려준 전체 예상 시간 | 접수 |
| `eta_drive_s` | REAL | | 적재 후 출발부터 도착까지의 예상 시간 | 접수, 출발 때 목적지가 바뀌면 다시 계산 |
| `canceled_by` | TEXT | | 취소한 사람 번호 | 취소 |
| `cancel_stage` | TEXT | | BEFORE_LOAD, LOADED, ARRIVED | 취소 |
| `fail_code` | INTEGER | | Nav2 오류 코드 | 실패 |
| `planned_length`, `actual_length` | REAL | | 적재 위치부터 작업자까지 계획한 / 실제로 달린 거리 | 적재 후 출발 / 종료 |
| `min_obstacle` | REAL | | 가장 가까웠던 장애물 거리 | 종료 |
| `blocked_count` | INTEGER | 예 | 막힌 횟수 (기본 0) | 막힐 때마다 |
| `recovery_count` | INTEGER | 예 | Nav2 복구 횟수 (기본 0) | 종료 |
| `battery_start`, `battery_end` | REAL | | 시작 / 종료 잔량 | 출발 / 종료 |
| `bag_path` | TEXT | | rosbag 위치 | 출발 |

- **반납:** 짐이 있는 채로 실패하거나 취소하면 `kind = RETURN` 임무를 새로 만든다. 원래 임무의 `has_cargo`를 0으로, 새 임무를 1로 바꾸는 일은 **한 트랜잭션**으로 한다. 짐이 두 곳에 있거나 사라진 것으로 기록되면 안 된다.

## 2. obstacle: 막힘 1건
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `obstacle_id` | INTEGER | 자동 | 번호 |
| `mission_id` | TEXT | 예 | 어느 임무에서 만났는지 |
| `detected_at` | REAL | 예 | 발견 시각 |
| `x`, `y` | REAL | 예 | 위치 (`map` 좌표) |
| `kind` | TEXT | 예 | PASSABLE, MOVING, BLOCKED |
| `direction` | TEXT | 예 | FORWARD 갈 때, RETURN 돌아올 때 |
| `gap_width` | REAL | | 남은 틈 |
| `wait_s` | REAL | | 기다린 시간 |
| `action` | TEXT | 예 | DETOUR, WAIT, TURN_BACK, ISOLATE |
| `cleared_at` | REAL | | 길이 열린 시각 |
| `expires_at` | REAL | | 이때까지 피한다 (다른 길이 있을 때) |

## 3. event: 상태 변화 1번
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `event_id` | INTEGER | 자동 | 번호 |
| `mission_id` | TEXT | | 임무 중이 아니면 비움 |
| `robot_id` | TEXT | 예 | 로봇 번호 |
| `at` | REAL | 예 | 바뀐 시각 |
| `phase` | TEXT | | 임무 단계 |
| `from_state`, `to_state` | TEXT | 뒤쪽만 | 이전 / 다음 동작 |
| `actor` | TEXT | | 정지·재개·취소한 사람. 로봇이 스스로 바꿨으면 비움 |
| `reason` | TEXT | 예 | 바뀐 이유 |
| `x`, `y`, `yaw` | REAL | | 그때의 로봇 위치 |
| `battery` | REAL | | 그때의 잔량 |

## 4. config: 설정 1벌
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `config_id` | INTEGER | 자동 | 번호 |
| `planner`, `controller` | TEXT | 예 | 사용한 방식 |
| `max_vel`, `max_accel`, `inflation_radius` | REAL | 예 | 최고 속도, 가속도, 팽창 반경 |
| `params_hash` | TEXT | 예 | `nav2.yaml` 전체의 해시. 같은 설정은 한 번만 저장 |

## 5. worker: 작업자 1명
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `worker_id` | TEXT | 예 | 작업자 번호 (이름 아님) |
| `marker_id` | INTEGER | 예 | 각반의 ArUco 번호 0–49. 두 사람이 같은 번호를 쓸 수 없음 |

로봇은 이 표로 카메라에 보인 번호가 **호출한 사람의 것인지** 확인한다 (BR-T02).

## 6. item: 제품 1종
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `item_id` | TEXT | 예 | 제품 번호 |
| `name` | TEXT | 예 | 제품 이름 |
| `weight_kg` | REAL | 예 | 1개 무게 (포장 포함). 0보다 커야 함 |
| `measured_at` | REAL | | 저울로 잰 시각. 비어 있으면 실측하지 않은 값 |


## 7. mission_item: 임무에 실을 제품 (종류마다 1행)
| 칸 | 형식 | 필수 | 뜻 | 저장 시점 |
|---|---|---|---|---|
| `mission_id` | TEXT | 예 | 임무 번호 | 접수 |
| `item_id` | TEXT | 예 | 제품 번호. 한 임무에 같은 제품은 한 행만 | 접수 |
| `requested_qty` | INTEGER | 예 | 호출한 개수 | 접수 |
| `loaded_qty` | INTEGER | | 실제로 실은 개수. 호출한 개수보다 많을 수 없음 | 적재 확인 |
| `unit_weight_kg` | REAL | 예 | 호출 때의 1개 무게 | 접수 |

- 무게를 복사해 두는 이유: 나중에 `item`의 무게를 고쳐도, 지난 임무가 어떤 무게로 판정됐는지 남아야 한다.
- 임무 1행과 제품 여러 행은 **한 트랜잭션**으로 저장한다. 중간에 실패하면 제품이 빠진 임무가 남는다.
- 반납 임무는 제품을 다시 저장하지 않는다. `parent_mission_id`로 원래 임무의 목록을 본다.

## 8. zone: 작업 구역 1곳
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `zone_id` | TEXT | 예 | 구역 번호 |
| `map_id` | TEXT | 예 | 좌표의 기준 지도. 지도를 바꾸면 구역 좌표도 다시 정해야 함 |
| `name` | TEXT | 예 | 구역 이름 |
| `x_min`, `y_min`, `x_max`, `y_max` | REAL | 예 | 구역 경계 (`map` 좌표) |
| `stop_x`, `stop_y`, `stop_yaw` | REAL | 예 | CCTV로 사람을 못 찾을 때 갈 정차 위치 |
| `camera_id` | TEXT | | 이 구역을 보는 CCTV. 비어 있으면 CCTV가 없는 구역 |

## 9. assignment: 날짜별 배정
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `work_date` | TEXT | 예 | 날짜 (YYYY-MM-DD) |
| `worker_id` | TEXT | 예 | 작업자 번호 |
| `zone_id` | TEXT | 예 | 배정된 구역. 하루에 여러 곳 가능. 호출 때 임무 노드가 읽어 목적지를 정함 |

- **CCTV 영상과 사람들의 위치는 DB에 넣지 않는다.** 배달 목적지만 남긴다 (BR-R10).

## 10. battery_health: 배터리 성능 1회 측정
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `robot_id` | TEXT | 예 | 로봇 번호 |
| `measured_at` | REAL | 예 | 잰 시각. 가장 최근 값을 쓴다 |
| `capacity_ah` | REAL | 예 | 방전하며 잰 실제 용량 |
| `avg_current_a` | REAL | 예 | 평균 소모 전류 (양수) |

- 로봇이 알려주는 용량을 그대로 믿지 않는다. 기록에서 `capacity`와 `design_capacity`가 모두 1.78 Ah로 같아, 노화가 반영된 값인지 알 수 없다.

## 11. account: 로그인 계정 1개
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `account_id` | TEXT | 예 | 로그인 번호 |
| `worker_id` | TEXT | | 작업자 번호. 역할이 `WORKER`면 꼭 있어야 함 |
| `role` | TEXT | 예 | `WORKER` 작업자, `LOADER` 적재 담당, `OPERATOR` 관제, `FOREMAN` 작업반장, `ADMIN` 관리자 |
| `password_hash` | TEXT | 예 | 비밀번호 해시. 원문은 저장하지 않음 |
| `consent_at` | REAL | | 위치정보 수집에 동의한 시각. 비어 있으면 호출을 받지 않음 (BR-R11) |

## 12. map: 지도 1장
| 칸 | 형식 | 필수 | 뜻 |
|---|---|---|---|
| `map_id` | TEXT | 예 | 지도 번호. 지금 쓰는 것은 `mdf_arena`. `mdf_arena_tripod`는 카메라 삼각대가 있던 예전 지도 (보관용) |
| `created_at` | REAL | 예 | 등록한 시각 |
| `image` | BLOB | 예 | PGM 파일 그대로 (`mdf_arena`는 51 KB) |
| `sha256` | TEXT | 예 | `image`의 해시. 꺼낼 때 깨졌는지 확인 |
| `width`, `height` | INTEGER | 예 | 칸 수 |
| `resolution` | REAL | 예 | 한 칸의 크기 (m) |
| `origin_x`, `origin_y`, `origin_yaw` | REAL | 예 | 왼쪽 아래 칸의 위치 |
| `mode`, `negate`, `occupied_thresh`, `free_thresh` | | 예 | `map.yaml`의 값 그대로 |
| `dock_x`, `dock_y`, `dock_yaw` | REAL | 예 | 충전독에 있을 때의 로봇 위치. 켤 때 처음 위치로 씀 |
| `load_x`, `load_y`, `load_yaw` | REAL | 예 | 짐을 싣고 반납하는 적재 위치 (`map` 좌표). 1번과 4번의 주행 목표. **값은 미정, 현장에서 잰다.** `schema.sql`과 `map_db.py`에는 아직 없음 |
| `active` | INTEGER | 예 | 지금 쓰는 지도면 1. 1장만 가능 |

- 등록과 선택은 `driving/map_db.py`로 한다. 진행 중인 임무가 있으면 바꿀 수 없다.

## 13. 자주 쓰는 조회
```sql
-- 0. 총무게와 5 kg 판정 (적재 전에는 호출한 개수, 적재 후에는 실은 개수로 계산)
SELECT round(sum(unit_weight_kg * coalesce(loaded_qty, requested_qty)) + :box, 3) AS payload_kg,
       round(sum(unit_weight_kg * coalesce(loaded_qty, requested_qty)) + :box, 3) <= 5.0 AS ok
FROM mission_item WHERE mission_id = :id;

-- 1. BR-T04: 적재 후 30 m 이내를 120초 안에 도착한 비율 (도착하지 못한 임무도 실패로 셈)
SELECT avg(coalesce(arrived_at - loaded_departed_at <= 120, 0)) FROM mission
WHERE kind = 'DELIVERY' AND loaded_departed_at IS NOT NULL AND planned_length <= 30
  AND result IS NOT NULL AND result <> 'CANCELED';

-- 2. 지금 피해야 할 막힌 곳
SELECT x, y FROM obstacle
WHERE kind = 'BLOCKED' AND cleared_at IS NULL AND expires_at > unixepoch('subsec');

-- 3. PC가 다시 켜졌을 때 되살릴 임무
SELECT mission_id, has_cargo,
       (SELECT phase FROM event e WHERE e.mission_id = m.mission_id ORDER BY at DESC, event_id DESC LIMIT 1) AS phase
FROM mission m WHERE result IS NULL AND started_at IS NOT NULL;

-- 4. 예상 시간의 평균 오차 (막힘 없이 성공한 임무만)
SELECT avg((arrived_at - loaded_departed_at) - eta_drive_s) FROM mission
WHERE result = 'SUCCESS' AND blocked_count = 0;

-- 5. 취소와 수령 확인이 겹쳐도 먼저 온 쪽만 기록
UPDATE mission SET result = 'CANCELED', canceled_by = :who, cancel_stage = :stage,
       finished_at = unixepoch('subsec')
WHERE mission_id = :id AND result IS NULL;   -- 바뀐 행이 0이면 이미 끝난 임무
```
- 1번의 `planned_length`는 **적재 위치부터 작업자까지**의 거리다. 전체 거리를 넣으면 30 m 조건이 틀어진다.

## 14. 규칙
- 연결할 때마다 `PRAGMA foreign_keys = ON`을 실행한다. SQLite는 기본으로 꺼져 있어, 없는 임무 번호도 저장된다.
- 기록 표(`mission`, `mission_item`, `obstacle`, `event`, `config`)는 임무 노드만 쓴다.
- 기준 표(`worker`, `zone`, `assignment`, `item`, `battery_health`, `account`)는 웹 서버만 쓴다. 작업반장·관리자 권한을 확인한 뒤 저장한다.
- `map`은 관리자가 `map_db.py`로만 쓴다. 로봇 쪽은 읽기만 한다.
- 웹 서버는 기록 표를 읽기만 한다. 두 프로그램이 함께 쓰므로 `PRAGMA journal_mode = WAL`과 `PRAGMA busy_timeout = 3000`을 켠다.
- `cargo_box_kg`를 정하지 않으면 5 kg 판정 결과가 비어 있다(NULL). 이때는 통과가 아니라 **거절**로 처리한다.
- 작업자 이름, 영상, LiDAR 원자료는 넣지 않는다.
- 보관 기간은 30일 이상 `[제안]`
