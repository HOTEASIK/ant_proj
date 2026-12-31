"""전역 설정. 환경변수로 바꿀 수 있다."""
import os
from zoneinfo import ZoneInfo

MONGO_URL = os.getenv("MONGO_URL", "mongodb://127.0.0.1:27017")
DB_NAME = "turtle_delivery"
KST = ZoneInfo("Asia/Seoul")

# 로봇 1대가 실을 수 있는 무게 (kg). 2대가 옮기는 자재는 두 배로 본다 (팀 확인 필요)
MAX_PAYLOAD_KG = float(os.getenv("MAX_PAYLOAD_KG", "5"))
# 배터리가 이 값(%)보다 낮은 로봇에는 새 배송을 주지 않는다 (팀 확인 필요)
MIN_BATTERY = float(os.getenv("MIN_BATTERY", "20"))
# 이 시간(초) 동안 상태가 안 들어온 로봇은 연결이 끊긴 것으로 보고 배정하지 않는다
ROBOT_TIMEOUT_SEC = float(os.getenv("ROBOT_TIMEOUT_SEC", "10"))

# 로봇 카메라 토픽. 앞에 /로봇이름/ 이 붙는다. 압축된 영상(CompressedImage)이어야 한다
CAMERA_TOPIC = os.getenv("CAMERA_TOPIC", "oakd/rgb/preview/image_raw/compressed")
# 0이면 로봇 위치와 카메라를 받지 않는다 (테스트용)
ROS_FEED = os.getenv("ROS_FEED", "1") == "1"
# PC4 rosbridge_server WebSocket 주소
ROSBRIDGE_URL = os.getenv("ROSBRIDGE_URL", "ws://192.168.101.79:9090")


# ---- DB 컬렉션 규칙 ----
# 서버가 켜질 때 database.create_collections()가 없는 컬렉션만 이 규칙으로 만든다.
# 규칙을 고치면 models도 같이 고친다. 어긋나면 tests/test_models.py가 실패한다.

def _object(required: list[str], **properties) -> dict:
    """MongoDB 규칙에서 '객체' 한 덩어리를 만든다."""
    return {"bsonType": "object", "required": required, "properties": properties}


def _all_required(**properties) -> dict:
    """모든 칸이 꼭 있어야 하는 '객체' 규칙을 만든다."""
    return _object([key for key in properties if key != "_id"], **properties)


_ID = {"bsonType": "objectId"}
_STR = {"bsonType": "string"}
_NUM = {"bsonType": "number"}
_BOOL = {"bsonType": "bool"}
_DATE = {"bsonType": "date"}
_COUNT = {"bsonType": "int", "minimum": 0}
_NOT_NEGATIVE = {"bsonType": "number", "minimum": 0}
_ID_OR_NULL = {"bsonType": ["objectId", "null"]}
_STR_OR_NULL = {"bsonType": ["string", "null"]}
_DATE_OR_NULL = {"bsonType": ["date", "null"]}

# 세션 1개는 하루. 밤 10시~다음 날 아침 6시는 전날 세션에 들어간다
_MODE = {"enum": ["낮", "밤"]}
_SESSION = {"session_id": {"bsonType": "string", "pattern": "^[0-9]{4}-[0-9]{2}-[0-9]{2}$"}, "mode": _MODE}

# 자재의 모양
_XY = {"bsonType": "array", "minItems": 2, "maxItems": 2, "items": _NUM}
_XYZ = {"bsonType": "array", "minItems": 3, "maxItems": 3, "items": _NUM}
_OUTLINE = {"bsonType": "array", "minItems": 3, "items": _XY}  # 테두리 점 3개 이상
_HOLES = {"bsonType": "array"}
_BELOW = _all_required(id=_STR, outline=_OUTLINE, holes=_HOLES, z_min=_NUM)  # 면 아래에 있는 것 (다리 등)
_SURFACE = _all_required(id=_STR, z=_NUM, outline=_OUTLINE, holes=_HOLES,
                         below={"bsonType": "array", "items": _BELOW})
_GEOMETRY = _all_required(
    size=_XYZ,  # 가로, 세로, 높이
    volume=_NOT_NEGATIVE,
    centroid=_XYZ,  # 모양의 중심
    support_surfaces={"bsonType": "array", "items": _SURFACE},  # 받칠 수 있는 면
)
# 자재의 무게와 재질
_PROPERTY = _object(
    ["mass_kg", "material", "solid"],
    mass_kg=_NOT_NEGATIVE,  # 1개 무게
    material=_STR,
    solid=_BOOL,  # 속이 차 있으면 true
    density=_NUM, friction_static=_NUM, elastic_modulus_GPa=_NUM, center_of_mass=_XYZ, notes=_STR,
)

_TURTLE_STATUS = _all_required(
    _id=_ID, **_SESSION,
    name=_STR,  # robot1, robot2
    state={"enum": ["대기", "배송중", "복귀중", "충전중", "오류"]},
    emergency_stop=_BOOL,
    battery={"bsonType": "number", "minimum": 0, "maximum": 100},  # %
    pos_x=_NUM, pos_y=_NUM,  # m
    updated_at=_DATE,
)

# 컬렉션 이름 → 저장할 때 DB가 검사하는 규칙
COLLECTIONS = {
    # 로봇의 현재 상태 (로봇당 1개, 덮어쓰기)
    "turtle_status": {"$jsonSchema": _TURTLE_STATUS},
    # 로봇 상태 기록 (이벤트마다 1개)
    "turtle_status_log": {"$jsonSchema": _TURTLE_STATUS},
    # 자재 목록 (자재 종류당 1개)
    "material_list": {
        "$jsonSchema": _object(
            ["mode", "name", "total_qty", "available_qty", "robot_count", "pickup_x", "pickup_y", "pickup_yaw"],
            _id=_ID, mode=_MODE, name=_STR,
            total_qty=_COUNT, available_qty=_COUNT,  # 전체 보유 수량, 지금 남은 수량
            robot_count={"enum": [1, 2, None]},  # 필요한 로봇 수. None은 판정 전
            pickup_x=_NUM, pickup_y=_NUM, pickup_yaw=_NUM,
            geometry=_GEOMETRY, property=_PROPERTY,  # 둘 다 없어도 된다
        ),
        # 남은 수량은 전체 수량을 넘을 수 없다
        "$expr": {"$lte": ["$available_qty", "$total_qty"]},
    },
    # 관리자가 맵에서 지정한 직사각형 구역과 로봇이 멈출 위치 (구역당 1개). 좌표는 모두 맵 좌표(m)
    "zone_list": {"$jsonSchema": _all_required(
        _id=_ID, **_SESSION, name=_STR,
        x1=_NUM, y1=_NUM, x2=_NUM, y2=_NUM,  # 직사각형의 마주 보는 두 꼭짓점
        area_yaw=_NUM,  # 직사각형이 맵 좌표에서 기울어진 각도 (rad)
        stop_x=_NUM, stop_y=_NUM, stop_yaw=_NUM)},
    # 맵 (맵당 1개, 최대 16MB). 기준 좌표와 resolution(1픽셀이 몇 m인지)은 map.yaml 값
    "map_list": {"$jsonSchema": _all_required(
        **_SESSION, name=_STR, pgm_file={"bsonType": "binData"}, resolution=_NUM,
        origin_x=_NUM, origin_y=_NUM, origin_yaw=_NUM, created_at=_DATE)},
    # 낮/밤 전환 기록 (가장 최근 것이 현재 모드)
    "mode_log": {"$jsonSchema": _all_required(**_SESSION, changed_at=_DATE, changed_by=_STR)},
    # 배송 기록 (요청당 1개). 필수가 아닌 칸은 요청할 때 아직 모르는 값
    "delivery_log": {"$jsonSchema": _object(
        ["session_id", "mode", "material_id", "quantity", "dest_zone", "status", "requested_at"],
        **_SESSION,
        material_id=_ID,  # material_list의 _id
        quantity={"bsonType": "int", "minimum": 1},
        dest_zone=_ID,  # zone_list의 _id
        marker_id=_STR_OR_NULL,  # 요청한 인부의 ArUco 번호
        robot_id=_ID_OR_NULL, robot_id_2=_ID_OR_NULL,  # turtle_status의 _id. 두 번째는 2대가 옮길 때만
        status={"enum": ["요청됨", "배정됨", "배송중", "도착", "완료", "실패", "취소"]},
        requested_at=_DATE,
        eta_at=_DATE_OR_NULL, departed_at=_DATE_OR_NULL, arrived_at=_DATE_OR_NULL,
        completed_at=_DATE_OR_NULL,  # 수령 확인 시각
        fail_reason=_STR_OR_NULL,
    )},
    # 인부 (인부당 1개)
    "worker_list": {"$jsonSchema": _object(
        ["session_id", "mode", "worker_id", "name", "marker_id"],
        _id=_ID, **_SESSION, worker_id={"bsonType": "int"}, name=_STR, marker_id=_STR,
        role={"enum": ["작업자", "관리자"]})},  # 없으면 작업자
    # ArUco 스캔 결과 (스캔할 때마다 1개, 실패도 저장)
    "aruco_log": {"$jsonSchema": _all_required(
        _id=_ID, **_SESSION, delivery_id=_ID, robot_id=_ID, marker_id=_STR, success=_BOOL, tried_at=_DATE)},
}
