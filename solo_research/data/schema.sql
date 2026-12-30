-- 단독 주행 기록 (SQLite). 시각은 UTC 기준 초(REAL), 거리 m, 각도 rad
PRAGMA foreign_keys = ON;

CREATE TABLE config (              -- 어떤 설정으로 달렸는지
  config_id    INTEGER PRIMARY KEY,
  planner      TEXT NOT NULL,
  controller   TEXT NOT NULL,
  max_vel      REAL NOT NULL,
  max_accel    REAL NOT NULL,
  inflation_radius REAL NOT NULL,
  params_hash  TEXT NOT NULL UNIQUE -- nav2.yaml 전체의 해시
);

CREATE TABLE map (                 -- 주행에 쓰는 지도 1장 (맵 파일을 통째로 저장)
  map_id       TEXT PRIMARY KEY,
  created_at   REAL NOT NULL,      -- 등록한 시각
  image        BLOB NOT NULL,      -- PGM 파일 그대로
  sha256       TEXT NOT NULL,      -- image의 해시. 꺼낼 때 깨졌는지 확인
  width        INTEGER NOT NULL CHECK (width > 0),   -- 칸 수
  height       INTEGER NOT NULL CHECK (height > 0),
  resolution   REAL NOT NULL CHECK (resolution > 0), -- 한 칸의 크기 (m)
  origin_x REAL NOT NULL, origin_y REAL NOT NULL, origin_yaw REAL NOT NULL, -- 왼쪽 아래 칸의 위치
  mode         TEXT NOT NULL DEFAULT 'trinary' CHECK (mode IN ('trinary','scale','raw')),
  negate       INTEGER NOT NULL DEFAULT 0 CHECK (negate IN (0,1)),
  occupied_thresh REAL NOT NULL, free_thresh REAL NOT NULL,
  dock_x REAL NOT NULL, dock_y REAL NOT NULL, dock_yaw REAL NOT NULL, -- 충전독에 있을 때의 로봇 위치. 처음 위치로 씀
  active       INTEGER NOT NULL DEFAULT 0 CHECK (active IN (0,1)),    -- 지금 쓰는 지도
  CHECK (free_thresh < occupied_thresh)
);
CREATE UNIQUE INDEX idx_map_active ON map(active) WHERE active = 1;   -- 쓰는 지도는 항상 1장 이하

CREATE TABLE battery_health (      -- 로봇별 배터리 실제 성능
  robot_id      TEXT NOT NULL,
  measured_at   REAL NOT NULL,
  capacity_ah   REAL NOT NULL CHECK (capacity_ah > 0),    -- 방전 시험으로 잰 실제 용량
  avg_current_a REAL NOT NULL CHECK (avg_current_a > 0),  -- 평균 소모 전류 (양수)
  PRIMARY KEY (robot_id, measured_at)
);

CREATE TABLE worker (              -- 작업자와 표식 번호 연결
  worker_id    TEXT PRIMARY KEY,   -- 이름이 아닌 번호
  marker_id    INTEGER NOT NULL UNIQUE CHECK (marker_id BETWEEN 0 AND 49) -- ArUco DICT_4X4_50
);

CREATE TABLE account (             -- 로그인 계정과 역할
  account_id    TEXT PRIMARY KEY,
  worker_id     TEXT UNIQUE REFERENCES worker(worker_id), -- 작업자 계정일 때만
  role          TEXT NOT NULL CHECK (role IN ('WORKER','LOADER','OPERATOR','FOREMAN','ADMIN')),
  password_hash TEXT NOT NULL,     -- 비밀번호 원문은 저장하지 않음
  consent_at    REAL,              -- 위치정보 수집 동의 시각 (BR-R11)
  CHECK (role <> 'WORKER' OR worker_id IS NOT NULL)
);
CREATE TABLE zone (                -- 작업 구역 (map 좌표의 직사각형)
  zone_id      TEXT PRIMARY KEY,
  map_id       TEXT NOT NULL REFERENCES map(map_id), -- 좌표의 기준이 되는 지도. 지도가 바뀌면 다시 재야 함
  name         TEXT NOT NULL,
  x_min REAL NOT NULL, y_min REAL NOT NULL, x_max REAL NOT NULL, y_max REAL NOT NULL,
  stop_x REAL NOT NULL, stop_y REAL NOT NULL, stop_yaw REAL NOT NULL, -- CCTV로 못 찾을 때 갈 정차 위치
  camera_id    TEXT,               -- 이 구역을 보는 CCTV. 비어 있으면 사각지대
  CHECK (x_min < x_max AND y_min < y_max)
);

CREATE TABLE assignment (          -- 작업반장이 아침에 정한 배정
  work_date    TEXT NOT NULL,      -- YYYY-MM-DD
  worker_id    TEXT NOT NULL REFERENCES worker(worker_id),
  zone_id      TEXT NOT NULL REFERENCES zone(zone_id),
  PRIMARY KEY (work_date, worker_id, zone_id)
);

CREATE TABLE item (                -- 제품 1종과 무게
  item_id      TEXT PRIMARY KEY,
  name         TEXT NOT NULL,
  weight_kg    REAL NOT NULL CHECK (weight_kg > 0), -- 1개 무게 (포장 포함)
  measured_at  REAL                -- 무게를 잰 시각
);

CREATE TABLE mission (             -- 임무 1건 = 1행
  mission_id   TEXT PRIMARY KEY,   -- UUID
  request_id   TEXT UNIQUE,        -- 호출 번호. 같은 호출의 중복 처리를 막음
  worker_id    TEXT REFERENCES worker(worker_id), -- 작업자 번호 (이름 아님)
  robot_id     TEXT NOT NULL,
  kind         TEXT NOT NULL CHECK (kind IN ('DELIVERY','RETURN','CHARGE','DAWN','TEST')), -- 배달 1건은 S1~S3을 모두 포함. 단계는 event에 기록
  parent_mission_id TEXT REFERENCES mission(mission_id), -- 반납이면 원래 임무
  config_id    INTEGER NOT NULL REFERENCES config(config_id),
  map_id       TEXT NOT NULL REFERENCES map(map_id),
  zone_id      TEXT REFERENCES zone(zone_id), -- 작업자가 있다고 한 구역
  goal_source  TEXT CHECK (goal_source IN ('CCTV','ZONE_STOP')), -- 목적지를 정한 방법
  goal_x REAL NOT NULL, goal_y REAL NOT NULL, goal_yaw REAL NOT NULL,
  payload_kg   REAL CHECK (payload_kg BETWEEN 0 AND 5), -- (제품 무게 x 개수)의 합 + 적재함 무게
  has_cargo    INTEGER NOT NULL DEFAULT 0 CHECK (has_cargo IN (0,1)), -- 짐이 실려 있는지. PC 재시작 때 복원용
  requested_at REAL NOT NULL,      -- 호출
  started_at   REAL,               -- 적재 위치로 출발
  loaded_departed_at REAL,         -- 적재를 마치고 출발. BR-T04 시작 시각
  arrived_at   REAL,               -- 호출자의 표식이 확인된 도착. BR-T04 끝 시각
  finished_at  REAL,               -- 임무 종료 (수령 확인, 실패, 취소)
  result       TEXT CHECK (result IN ('SUCCESS','FAILED','CANCELED','ISOLATED')),
  eta_s        REAL,               -- 호출 때 알려준 예상 시간. 실제와 비교해 계산식을 고침
  eta_drive_s  REAL,               -- 적재 후 출발~도착 예상 시간 (BR-T04)
  canceled_by  TEXT,               -- 취소한 작업자 또는 관제 번호
  cancel_stage TEXT CHECK (cancel_stage IN ('BEFORE_LOAD','LOADED','ARRIVED')),
  fail_code    INTEGER,            -- Nav2 오류 코드 (예: 208 경로 없음)
  planned_length REAL, actual_length REAL,
  min_obstacle REAL,               -- 가장 가까웠던 장애물 거리
  blocked_count  INTEGER NOT NULL DEFAULT 0,
  recovery_count INTEGER NOT NULL DEFAULT 0,
  battery_start REAL, battery_end REAL,
  bag_path     TEXT                -- 연결된 rosbag 위치
);

CREATE TABLE mission_item (        -- 임무에 실을 제품. 종류마다 1행
  mission_id    TEXT NOT NULL REFERENCES mission(mission_id),
  item_id       TEXT NOT NULL REFERENCES item(item_id),
  requested_qty INTEGER NOT NULL CHECK (requested_qty > 0),  -- 호출한 개수
  loaded_qty    INTEGER CHECK (loaded_qty BETWEEN 0 AND requested_qty), -- 실제로 실은 개수. 비어 있으면 적재 전
  unit_weight_kg REAL NOT NULL CHECK (unit_weight_kg > 0),   -- 호출 때의 1개 무게
  PRIMARY KEY (mission_id, item_id)
);

CREATE TABLE obstacle (            -- 막힘 1건 = 1행
  obstacle_id  INTEGER PRIMARY KEY,
  mission_id   TEXT NOT NULL REFERENCES mission(mission_id),
  detected_at  REAL NOT NULL,
  x REAL NOT NULL, y REAL NOT NULL,
  kind         TEXT NOT NULL CHECK (kind IN ('PASSABLE','MOVING','BLOCKED')),
  direction    TEXT NOT NULL CHECK (direction IN ('FORWARD','RETURN')),
  gap_width    REAL,               -- 남은 틈
  wait_s       REAL,               -- 기다린 시간
  action       TEXT NOT NULL CHECK (action IN ('DETOUR','WAIT','TURN_BACK','ISOLATE')),
  cleared_at   REAL,               -- 길이 열린 시각
  expires_at   REAL                -- 다른 길이 있을 때 이때까지 피한다 (기본 30초)
);

CREATE TABLE event (               -- 상태가 바뀔 때마다 1행
  event_id     INTEGER PRIMARY KEY,
  mission_id   TEXT REFERENCES mission(mission_id),
  robot_id     TEXT NOT NULL,
  at           REAL NOT NULL,
  phase        TEXT,               -- 임무 단계 (docs/standards/변수정의.md 2절)
  from_state   TEXT, to_state TEXT NOT NULL,
  actor        TEXT,               -- 정지·재개·취소한 사람 번호. 로봇이 스스로 바꿨으면 비움
  reason       TEXT NOT NULL,      -- 허용 값은 docs/standards/변수정의.md 2절
  x REAL, y REAL, yaw REAL,
  battery      REAL
);
CREATE INDEX idx_event_mission ON event(mission_id, at);
CREATE INDEX idx_obstacle_active ON obstacle(expires_at);
