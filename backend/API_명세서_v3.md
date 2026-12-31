# 자재 배송 터틀봇 API 명세서 v3

2026-12-30 기준. 현재 DB(`turtle_delivery`)와 `전체_시스템_플로우차트.drawio`에 맞췄습니다. 이전 명세서(v1, v2)는 쓰지 않습니다.

**현재 상태:** DB를 쓰는 기능은 모두 동작합니다. **로봇(ROS) 연결과 웹캠 영상은 아직입니다.** 그래서 배송을 요청하면 저장은 되지만, 로봇 상태가 들어오기 전까지 `요청됨`에서 기다립니다.

- 주소 앞에 `http://<PC3의 IP>:8000`을 붙입니다. 직접 눌러보는 문서는 `/docs`입니다.
- `session_id`와 `mode`는 서버가 넣으므로 저장 요청에 보내지 않습니다. (`POST /api/mode`의 `mode`만 예외)
- "출처"가 **팀**이면 플로우차트에 적힌 주소, **추가**면 이번에 새로 제안한 주소입니다.

## v2에서 바뀐 것

| 바뀐 점 | 내용 |
|---|---|
| 자재 `critic` → `property` | 이름이 바뀌었고 이제 생략 가능(생략하면 기본값). `critic`으로 보내면 `422` |
| 자재 `session_id` 삭제 | 자재 응답에는 `mode`만 있음 |
| 자재 `robot_count` | 0(비정형) 삭제. 1, 2, `null`만 가능 |
| 로봇 `emergency_stop` 추가 | 비상정지 중이면 `true` |
| `GET /api/robots/logs` 추가 | 로봇 상태 기록 (`turtle_status_log`) |
| `POST /api/robots/stop`, `/release` 추가 | 비상정지와 해제 |
| `POST /api/login` 추가 | 이름과 `worker_id`로 로그인. 비밀번호 없음 |

## 정한 것

- **로봇 배정은 서버가 합니다.** 쉬는 로봇에 배송을 한 건씩만 보냅니다. 모두 바쁘면 서버에서 `요청됨`으로 기다립니다. 그동안 예상 도착 시각(`eta_at`)은 `null`입니다.
- **재고(`available_qty`)는 배송을 요청하는 순간 서버가 뺍니다.** 취소하거나 실패하면 되돌립니다. 로봇 쪽에서는 `material_list`의 재고를 바꾸면 안 됩니다.
- **화면은 이 서버와 같은 주소에서 띄웁니다.** 다른 주소의 화면에서 요청을 보내는 허용 설정(CORS)은 넣지 않았습니다.

## 엔드포인트 전체 목록

메서드와 주소를 합친 것이 엔드포인트 하나입니다. HTTP 31개, WebSocket 3개입니다.

| 번호 | 분류 | 엔드포인트 | 하는 일 |
|---|---|---|---|
| 1 | 로그인 | `POST /api/login` | 이름과 인부 ID로 로그인 |
| 2 | 배송 | `POST /api/deliveries` | 터틀봇 호출, 보충 신청 |
| 3 | 배송 | `GET /api/deliveries` | 배송 기록 |
| 4 | 배송 | `GET /api/deliveries/{delivery_id}` | 배송 한 건 |
| 5 | 배송 | `POST /api/deliveries/{delivery_id}/load` | 적재 확인 (적재 담당) |
| 6 | 배송 | `POST /api/deliveries/{delivery_id}/zone` | 지금 있는 구역 확인 (작업자) |
| 7 | 배송 | `POST /api/deliveries/{delivery_id}/complete` | 수령 확인 (작업자) |
| 8 | 배송 | `POST /api/deliveries/{delivery_id}/hold` | 아직 내리는 중, 출발 보류 (작업자) |
| 9 | 배송 | `POST /api/deliveries/{delivery_id}/unload` | 짐 내림 확인 |
| 10 | 배송 | `POST /api/deliveries/{delivery_id}/cancel` | 배송 취소 |
| 11 | 배송 | `POST /api/deliveries/{delivery_id}/resume` | 멈춘 로봇 재개 승인 (관리자) |
| 12 | 모드 | `GET /api/mode` | 현재 모드와 세션 |
| 13 | 모드 | `POST /api/mode` | 낮/밤 전환 |
| 14 | 로봇 | `GET /api/robots` | 로봇 상태 |
| 15 | 로봇 | `GET /api/robots/logs` | 로봇 상태 기록 |
| 16 | 로봇 | `POST /api/robots/stop` | 비상정지 (작업자, 관리자) |
| 17 | 로봇 | `POST /api/robots/release` | 비상정지 해제 (작업자, 관리자) |
| 18 | 자재 | `GET /api/materials` | 자재와 재고 목록 |
| 19 | 자재 | `POST /api/materials` | 자재 등록 |
| 20 | 자재 | `PATCH /api/materials/{material_id}` | 자재 수정 |
| 21 | 구역 | `GET /api/zones` | 구역 목록 |
| 22 | 구역 | `POST /api/zones` | 구역 지정 (직사각형) |
| 23 | 구역 | `PATCH /api/zones/{zone_id}` | 구역 수정 |
| 24 | 구역 | `DELETE /api/zones/{zone_id}` | 구역 삭제 |
| 25 | 인부 | `GET /api/workers` | 인부 목록 |
| 26 | 인부 | `POST /api/workers` | 인부 등록 |
| 27 | 인부 | `GET /api/workers/{worker_id}` | 인부 한 명 |
| 28 | 인부 | `PATCH /api/workers/{worker_id}` | 인부 수정 |
| 29 | 맵 | `GET /api/maps/latest` | 가장 최근 맵 정보 |
| 30 | 맵 | `GET /api/maps/{map_id}/file` | 맵 pgm 파일 |
| 31 | 맵 | `GET /api/maps/{map_id}/shape` | 화면에 그릴 반듯한 맵 |
| 32 | 맵 | `POST /api/maps` | 맵 올리기 |
| 33 | 성능 분석 | `GET /api/analytics` | ArUco 인식률, 평균 이동 시간 |
| 34 | 실시간 | `WebSocket /ws/state` | 내 배송 상태, 예상 도착 시각 |
| 35 | 실시간 | `WebSocket /ws/cctv` | 웹캠 영상, 로봇 좌표 |
| 36 | 실시간 | `WebSocket /ws/camera/{name}` | 로봇 카메라 |
| 37 | 실시간 | `WebSocket /ws/admin` | 로봇 상태, 자재 재고 |

아래부터는 분류별 상세 설명입니다.

## 요청이 거절될 때

`{"detail": "이유"}` 모양으로 옵니다. 화면에 `detail`을 그대로 보여주면 됩니다. (`422`는 `detail`이 목록일 수 있습니다)

| 번호 | 뜻 |
|---|---|
| `400` | 없는 자재·구역·인부, 무게 초과, 무게나 `robot_count` 미입력, 낮인데 `marker_id` 없음 |
| `401` | 로그인할 때 이름이나 인부 ID가 틀림 |
| `403` | 이 배송을 요청한 인부가 아님 |
| `404` | 주소에 적은 배송·자재·인부 등이 없음 |
| `409` | 지금 상태에서 할 수 없음, 재고 부족, 이미 쓰는 번호, 이미 그 모드임, 로봇이 거절함 |
| `413` | 맵 파일이 15MB보다 큼 |
| `422` | 보낸 값의 형식이 틀림, DB 규칙에 맞지 않음 |
| `503` | DB가 꺼져 있음 |

## 로그인 (`worker_list`)

| 메서드 | 주소 | 하는 일 | 출처 |
|---|---|---|---|
| POST | `/api/login` | 이름과 인부 ID로 로그인 | 추가 |

- 요청 본문: `{"worker_id": 1, "name": "홍길동"}`. 비밀번호는 없습니다.
- 둘 다 `worker_list`의 같은 인부와 맞으면 그 인부의 정보(`marker_id`, `role` 포함)를 돌려주고, 아니면 `401`입니다.
- 화면은 받은 `marker_id`를 기억해 두고, 터틀봇 호출이나 수령 확인 요청에 넣어 보냅니다. 로그인 토큰은 쓰지 않습니다.
- `role`은 `작업자` 또는 `관리자`입니다. 로그인하면 관리자는 `/admin`, 작업자는 `/worker`로 갑니다.
- 관리자 지정: `PATCH /api/workers/{worker_id}`에 `{"role": "관리자"}`. 등록할 때 `role`을 빼면 `작업자`입니다.
- **로그인은 화면만 막습니다.** API 주소를 직접 부르면 로그인 없이도 동작합니다.

## 배송 (`delivery_log`)

| 메서드 | 주소 | 하는 일 | 연결되는 ROS | 출처 |
|---|---|---|---|---|
| POST | `/api/deliveries` | ① 터틀봇 호출, ⑤ 보충 신청 | 1대 `mission/call`, 2대 `carry/request` | 팀 |
| GET | `/api/deliveries` | ⑧ 배송 기록. `session_id`, `mode`, `status`, `marker_id`, `limit`으로 거르기 | - | 팀 |
| GET | `/api/deliveries/{delivery_id}` | 배송 한 건 | - | 추가 |
| POST | `/api/deliveries/{delivery_id}/load` | 적재 확인 | `mission/confirm_load`, `carry/confirm_load` | 팀 |
| POST | `/api/deliveries/{delivery_id}/zone` | 지금 있는 구역 확인 | `mission/confirm_zone` | 팀 |
| POST | `/api/deliveries/{delivery_id}/complete` | ② 수령 확인 | `mission/confirm_receipt` | 팀 |
| POST | `/api/deliveries/{delivery_id}/hold` | 아직 내리는 중, 출발 보류 | `mission/hold_departure` | 추가 |
| POST | `/api/deliveries/{delivery_id}/unload` | 짐 내림 확인 | `mission/confirm_unload`, `carry/confirm_unload` | 팀 |
| POST | `/api/deliveries/{delivery_id}/cancel` | 취소 | `mission/cancel` | 추가 |
| POST | `/api/deliveries/{delivery_id}/resume` | 멈춘 로봇 재개 승인 | `mission/resume` | 추가 |

"추가"인 hold, cancel, resume은 ROS 서비스는 정해져 있는데 웹 주소가 없어서 만들었습니다.

| 주소 | 요청 본문 |
|---|---|
| `POST /api/deliveries` | `{"material_id": "...", "quantity": 1, "dest_zone": "...", "marker_id": "3"}` (밤에는 `marker_id` 생략 가능) |
| `/load` | `{"operator": "담당자", "quantity": 1, "allow_short": false}` |
| `/zone` | `{"marker_id": "3", "zone_id": "..."}` |
| `/complete`, `/hold` | `{"marker_id": "3"}` |
| `/unload` | `{"operator": "담당자"}` |
| `/cancel` | `{"requested_by": "3"}` |
| `/resume` | `{"approved_by": "관리자"}` |

### 상태가 바뀌는 때

`요청됨` → `배정됨` → `배송중` → `도착` → `완료` (중간에 `실패` / `취소`)

| 주소 | 누를 수 있는 상태 | 결과 |
|---|---|---|
| `POST /api/deliveries` | - | 재고를 빼고 `요청됨`. 쉬는 로봇이 있으면 바로 `배정됨` |
| `/load` | `배정됨` | 상태 그대로. 덜 실었으면 `allow_short: true`일 때만 받고, 남은 만큼 재고로 돌림 |
| `/zone` | `배정됨`, `배송중` | `dest_zone`이 보낸 구역으로 바뀜 |
| `/complete` | `도착` | `완료` |
| `/hold` | `도착`, `완료` | 상태 그대로 |
| `/unload` | `도착`, `실패`, `취소` | `도착`이면 `완료`, 나머지는 그대로 |
| `/cancel` | `요청됨`, `배정됨`, `배송중` | `취소`, 재고를 되돌림 |
| `/resume` | 로봇이 배정된 배송 | 상태 그대로 |

`배송중`, `도착`, `실패`는 로봇이 알려줄 때 서버가 바꿉니다. `실패`도 재고를 되돌립니다.

로봇은 `대기` 상태, 비상정지 아님, 배터리 20% 이상, 최근 10초 안에 상태가 들어온 것 중에서 싣는 곳에 가까운 순서로 배정합니다.

## 나머지

| 메서드 | 주소 | 하는 일 | 컬렉션 | 출처 |
|---|---|---|---|---|
| GET | `/api/mode` | 현재 모드와 세션 | mode_log | 추가 |
| POST | `/api/mode` | ④ 낮/밤 전환 | mode_log | 팀 |
| GET | `/api/robots` | ⑥ 로봇 상태 (`emergency_stop` 포함) | turtle_status | 팀 |
| POST | `/api/robots/stop` | 비상정지 | turtle_status, turtle_status_log | 추가 |
| POST | `/api/robots/release` | 비상정지 해제 | turtle_status, turtle_status_log | 추가 |
| GET | `/api/robots/logs` | 로봇 상태 기록. `session_id`, `mode`, `name`, `limit`으로 거르기 | turtle_status_log | 추가 |
| GET | `/api/materials` | ⑦ 자재와 재고 | material_list | 팀 |
| POST | `/api/materials` | 자재 등록 | material_list | 추가 |
| PATCH | `/api/materials/{material_id}` | 자재 수정 (재고, `robot_count` 판정, `property` 입력 등) | material_list | 추가 |
| GET, POST | `/api/zones` | 구역 목록, 등록 | zone_list | 추가 |
| PATCH | `/api/zones/{zone_id}` | 구역 수정 | zone_list | 추가 |
| DELETE | `/api/zones/{zone_id}` | 구역 삭제. 이 구역으로 가는 배송이 있으면 `409` | zone_list | 추가 |
| GET, POST | `/api/workers` | 인부 목록, 등록 | worker_list | 추가 |
| GET, PATCH | `/api/workers/{worker_id}` | 인부 한 명, 수정 (인부 ID, 예: `1`) | worker_list | 추가 |
| GET | `/api/maps/latest` | 가장 최근 맵 정보 | map_list | 추가 |
| GET | `/api/maps/{map_id}/file` | 맵 pgm 파일 | map_list | 추가 |
| GET | `/api/maps/{map_id}/shape` | 화면용 맵. `angle`은 원래 맵이 기울어진 각도(rad), `rings`는 똑바로 세운 바닥 테두리(m) | map_list | 추가 |
| POST | `/api/maps` | 맵 올리기 (파일 전송 형식) | map_list | 추가 |
| GET | `/api/analytics` | ⑨ ArUco 인식률, 평균 이동 시간 | aruco_log, delivery_log | 팀 |

`turtle_status`, `turtle_status_log`, `aruco_log`에 저장하는 주소는 없습니다. 플로우차트에서 이 값은 웹 요청이 아니라 ROS 쪽에서 들어옵니다.

## 실시간 (WebSocket)

| 주소 | 받는 값 | 출처 |
|---|---|---|
| `/ws/state?marker_id=3` | ② 내 배송 상태, 예상 도착 시각 | 팀 (`marker_id`는 추가) |
| `/ws/cctv` | ③ 웹캠 영상, 로봇 실시간 위치 | 팀 |
| `/ws/camera/{name}` | 로봇 카메라. 예: `/ws/camera/robot4` | 추가 |
| `/ws/admin` | ⑥ 로봇 상태, ⑦ 자재 재고 | 팀 |

1초마다(`/ws/cctv`는 0.5초마다) 아래 모양으로 옵니다. 문제가 있으면 `{"detail": "이유"}`가 옵니다.

| 주소 | 모양 |
|---|---|
| `/ws/state` | `{"deliveries": [배송, ...]}` 이번 세션의 내 배송, 최근 순 10건. 예상 도착은 `eta_at` |
| `/ws/cctv` | `{"image": null, "robots": [{"id", "name", "pos_x", "pos_y", "pos_yaw", "connected", "moving", "docked", "emergency_stop", "updated_at"}]}` 영상은 웹캠 연결 전이라 `null` |
| `/ws/admin` | `{"mode": 모드, "robots": [로봇, ...], "materials": [자재, ...]}` 자재의 `geometry`는 뺌 |
| `/ws/camera/{name}` | 사진 한 장(JPEG)씩 바이트로. 영상이 끊기면 `{"detail": "이유"}` |

`/ws/cctv`와 `/ws/admin`의 로봇 위치는 ROS `/{name}/amcl_pose`에서 바로 받은 값이고 **DB에 저장하지 않습니다.** 아직 받은 적이 없으면 `null`입니다. `moving`(움직이는 중)은 `/{name}/odom`의 속도로, `docked`(도킹 중)는 `/{name}/dock_status`로 정하고, 5초 동안 값이 없으면 `null`입니다. 카메라는 `/{name}/oakd/rgb/preview/image_raw/compressed`를 받고, 역시 저장하지 않습니다.

## 구역 지정

```json
{"name": "자재 하역장", "x1": -3.1, "y1": 0.7, "x2": 0.0, "y2": -0.2, "area_yaw": 0.0377}
```

- `x1, y1, x2, y2`는 직사각형의 마주 보는 두 꼭짓점(맵 좌표, m), `area_yaw`는 직사각형이 기울어진 각도(rad)입니다. 어느 모서리부터 보내도 됩니다.
- 정차 위치 `stop_x, stop_y, stop_yaw`는 서버가 직사각형의 가운데로 정합니다. 다르게 하려면 `PATCH`로 따로 고칩니다.
- 한 변이 0.3m보다 짧거나 가운데가 벽에서 0.2m 안이면 `400`, 같은 이름이 있으면 `409`입니다.

## 비상정지

**아직 로봇(ROS)과 연결 전이라 실제 로봇은 멈추지 않습니다.** 응답의 `robot_connected`가 `false`면 DB에 기록만 된 것입니다.

| 주소 | 요청 본문 | ROS |
|---|---|---|
| `POST /api/robots/stop` | `{"requested_by": "3"}` | 로봇마다 `safety/stop` |
| `POST /api/robots/release` | `{"approved_by": "해제한 사람 이름"}` | 배송 중이면 `mission/resume`, 아니면 `safety/unlock` |

- `"name": "robot4"`을 같이 보내면 그 로봇만, 빼면 모든 로봇입니다. 둘이 같이 옮기는 중이면 짝도 함께 멈추고 함께 풀립니다.
- 응답: `{"done": ["robot4"], "failed": ["robot5"], "robot_connected": true}`. `failed`는 응답이 없는 로봇이니 실제 정지 버튼을 눌러야 합니다.
- 멈춘 로봇에는 새 배송을 배정하지 않습니다.

## 화면

| 주소 | 화면 |
|---|---|
| `/` | 로그인 (이름, 인부 ID) |
| `/worker` | 작업자 (휴대폰) |
| `/admin` | 관리자 (PC). `role`이 `관리자`인 사람만. 아니면 `/`로 돌아감 |

HTML은 `app/templates`, 디자인과 동작 코드는 `app/static`에 있습니다.

## 자재 등록 예시

```json
{
  "name": "MDF 탁자", "total_qty": 3, "available_qty": 3, "robot_count": null,
  "pickup_x": 0.6, "pickup_y": 0.6, "pickup_yaw": 0,
  "property": {"mass_kg": 15, "material": "MDF", "solid": true, "density": 700}
}
```

- `robot_count`: 1 로봇 1대, 2 로봇 2대, `null` 판정 전. 빼면 안 되고 `null`이라도 보내야 합니다.
- **`robot_count`가 `null`인 자재의 배송 요청은 `400`으로 거절합니다.** 먼저 `PATCH /api/materials/{material_id}`로 1이나 2를 넣어야 합니다.
- `property`를 모르면 칸을 빼면 됩니다. 서버가 기본값 `{"mass_kg": 0, "material": "없음", "solid": false}`를 넣습니다.
- **`mass_kg`가 0이면 "무게 미입력"이라는 뜻입니다.** 무게를 모르면 5kg 제한을 확인할 수 없으므로, 이런 자재의 배송 요청은 `400`으로 거절합니다.
- `geometry`도 모르면 칸을 빼면 됩니다. 기본값은 없고, 응답에서도 칸이 빠집니다.
- `property`와 `geometry`를 `null`로 보내면 거절됩니다(`422`).
- `property`를 넣는다면 `mass_kg`, `material`, `solid`는 꼭 있어야 합니다.
- `property`는 나중에 `PATCH /api/materials/{material_id}`로 입력할 수 있습니다. 통째로 바뀌므로 전체를 보냅니다. 수정할 때 `property`를 빼면 기존 값이 그대로 남습니다.

## 팀에서 맞춰야 할 것

- [ ] **자재 필드 이름:** 플로우차트는 `needs_two_robots`, `unit_weight_kg`인데 DB는 `robot_count`, `property.mass_kg`로 바뀜
- [x] **로봇 이름:** robot4, robot5로 정함. DB `turtle_status`도 바꿈
- [ ] **`mission_id`:** ROS에서 쓰지만 DB에 저장할 칸이 없음. `delivery_log`의 `_id`를 그대로 쓰면 해결됨 (제안)
- [ ] **무게 제한:** 지금은 1대 5kg, 2대 10kg으로 막음. 2대 기준은 임시값. MDF 탁자(15kg)는 2대로도 초과
- [ ] **배정 기준:** 배터리 20% 이상, 10초 안에 상태 수신은 임시값
- [ ] **ROS 연결:** `ant_interfaces` 패키지, `carry/request` 형식, `mission/state`의 `phase`·`state` 값 목록이 필요
- [ ] **`aruco_log` 저장:** 인식 노드가 직접 저장할지, 서버가 받아서 저장할지
- [ ] **로그인 토큰:** 플로우차트의 호출 화살표에 `로그인 토큰: string`이 있음. 토큰을 쓰지 않으므로 지우기 (제안)
- [ ] **적재 담당의 로그인:** 지금은 관리자 화면에서 적재를 확인함. 따로 로그인이 필요한지
