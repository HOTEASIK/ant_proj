"""PC4 rosbridge_server(WebSocket JSON)를 통해 로봇 위치, 속도, 도킹 여부, 카메라 영상, 현장 인원 요약을 받는 곳.

가장 최근 값만 메모리에 두고 DB에는 저장하지 않는다.
PC3는 ROS 2 미설치 환경이므로 rclpy 대신 websockets 기반 rosbridge 클라이언트로 동작한다.
"""
import asyncio
import base64
import json
import logging
import math
import time
from collections import Counter

import websockets

from .config import CAMERA_TOPIC, ROS_FEED, ROSBRIDGE_URL

log = logging.getLogger("uvicorn.error")

poses: dict[str, dict] = {}  # 이름 → {"pos_x", "pos_y", "pos_yaw"} (맵 좌표, m와 rad)
frames: dict[str, tuple[float, bytes]] = {}  # 이름 → (받은 시각, 사진 한 장)
motions: dict[str, tuple[float, float]] = {}  # 이름 → (속도를 받은 시각, 마지막으로 움직인 시각)
docks: dict[str, tuple[float, bool]] = {}  # 이름 → (받은 시각, 도킹 중이면 True)
zone_people: dict[str, dict] = {}  # zone_id → {"camera_id", "person_count", "ground_positions", "updated_at"}
connected: set[str] = set()  # 지금 위치를 보내고 있는 로봇
viewers: Counter = Counter()  # 이름 → 카메라를 보고 있는 화면 수. 보는 사람이 없으면 영상을 받지 않는다

MOVING_SPEED = 0.02  # m/s. 이보다 빠르면 움직이는 것으로 본다
MOVING_TURN = 0.05   # rad/s. 제자리에서 도는 것도 움직이는 것으로 본다
MOVING_HOLD_SEC = 1  # 잠깐 멈칫할 때 글자가 깜빡이지 않게 이 시간 동안은 움직이는 것으로 본다
QUIET_SEC = 5        # 이 시간 동안 새 값이 없으면 모르는 것으로 본다
RECONNECT_SEC = 3.0

_task: asyncio.Task | None = None
_stop_event: asyncio.Event | None = None
_ws = None
_pending_calls: dict[str, asyncio.Future] = {}
_req_seq = 0


def moving(name: str) -> bool | None:
    """로봇이 지금 움직이는지. 속도가 들어오지 않으면 None"""
    received, moved = motions.get(name, (-math.inf, -math.inf))
    now = time.monotonic()
    return None if now - received > QUIET_SEC else now - moved < MOVING_HOLD_SEC


def docked(name: str) -> bool | None:
    """로봇이 도킹 중인지. 도킹 상태가 들어오지 않으면 None"""
    received, value = docks.get(name, (-math.inf, False))
    return None if time.monotonic() - received > QUIET_SEC else value


def is_bridge_connected() -> bool:
    """PC4 rosbridge_server와 WebSocket이 연결되어 있는지."""
    return _ws is not None


async def send_json(payload: dict) -> None:
    """활성 rosbridge WebSocket으로 JSON 메시지를 전송한다."""
    if _ws is None:
        raise ConnectionError("rosbridge WebSocket is not connected")
    await _ws.send(json.dumps(payload))


async def call_service(service: str, args: dict | None = None, timeout: float = 2.0) -> dict:
    """rosbridge call_service 요청을 보내고 service_response를 기다린다."""
    global _req_seq
    if _ws is None:
        raise ConnectionError("rosbridge WebSocket is not connected")
    _req_seq += 1
    req_id = f"srv_{_req_seq}"
    loop = asyncio.get_running_loop()
    fut: asyncio.Future = loop.create_future()
    _pending_calls[req_id] = fut
    try:
        await send_json({
            "op": "call_service",
            "id": req_id,
            "service": service,
            "args": args or {},
        })
        return await asyncio.wait_for(fut, timeout=timeout)
    finally:
        _pending_calls.pop(req_id, None)


def start(names: list[str]) -> None:
    """FastAPI 이벤트 루프에서 rosbridge 수신 태스크를 시작한다."""
    global _task, _stop_event
    if not ROS_FEED:
        return
    try:
        loop = asyncio.get_running_loop()
    except RuntimeError:
        log.warning("실행 중인 asyncio 이벤트 루프가 없어 rosbridge 클라이언트를 시작하지 않습니다")
        return
    if _task is not None and not _task.done():
        return
    _stop_event = asyncio.Event()
    _task = loop.create_task(_connect_loop(names), name="rosbridge_feed")


def stop() -> None:
    """서버 종료 시 rosbridge 수신 태스크를 중지한다."""
    if _stop_event is not None:
        _stop_event.set()
    if _task is not None and not _task.done():
        _task.cancel()


def _set_bridge_connected(flag: bool) -> None:
    from . import ros
    ros.CONNECTED = flag


def _save_pose(name: str, pose: dict) -> None:
    p = pose.get("position", {})
    q = pose.get("orientation", {})
    w, x, y, z = q.get("w", 1.0), q.get("x", 0.0), q.get("y", 0.0), q.get("z", 0.0)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y ** 2 + z ** 2))
    poses[name] = {"pos_x": float(p.get("x", 0.0)), "pos_y": float(p.get("y", 0.0)), "pos_yaw": yaw}
    connected.add(name)


def _handle_topic(topic: str, msg: dict, last_seen: dict[str, float]) -> None:
    if topic == "/cctv/zone_people":
        zid = msg.get("zone_id", "")
        if zid:
            zone_people[zid] = {
                "camera_id": msg.get("camera_id", ""),
                "person_count": int(msg.get("person_count", 0)),
                "ground_positions": msg.get("ground_positions", []),
                "updated_at": time.monotonic(),
            }
        return

    parts = topic.lstrip("/").split("/", 1)
    if len(parts) < 2:
        return
    name, subtopic = parts
    now = time.monotonic()
    last_seen[name] = now

    if subtopic == "amcl_pose":
        _save_pose(name, msg.get("pose", {}).get("pose", {}))
    elif subtopic == "odom":
        twist = msg.get("twist", {}).get("twist", {})
        vx = float(twist.get("linear", {}).get("x", 0.0))
        wz = float(twist.get("angular", {}).get("z", 0.0))
        is_moving = abs(vx) > MOVING_SPEED or abs(wz) > MOVING_TURN
        motions[name] = (now, now if is_moving else motions.get(name, (0.0, -math.inf))[1])
    elif subtopic == "dock_status":
        docks[name] = (now, bool(msg.get("is_docked", False)))
    elif subtopic == CAMERA_TOPIC:
        raw = msg.get("data", b"")
        data = base64.b64decode(raw) if isinstance(raw, str) else bytes(raw)
        frames[name] = (now, data)


async def _subscribe_base(ws, names: list[str]) -> None:
    subs = [
        ("/cctv/zone_people", "amr_interfaces/msg/ZonePeople"),
    ]
    for name in names:
        subs.extend([
            (f"/{name}/amcl_pose", "geometry_msgs/msg/PoseWithCovarianceStamped"),
            (f"/{name}/odom", "nav_msgs/msg/Odometry"),
            (f"/{name}/dock_status", "irobot_create_msgs/msg/DockStatus"),
        ])
    for topic, msg_type in subs:
        await ws.send(json.dumps({"op": "subscribe", "topic": topic, "type": msg_type}))


async def _sync_camera_subs(ws, names: list[str], subscribed_cams: set[str], last_seen: dict[str, float]) -> None:
    now = time.monotonic()
    for name in names:
        if name in connected and now - last_seen.get(name, -math.inf) > QUIET_SEC:
            connected.discard(name)

        cam_topic = f"/{name}/{CAMERA_TOPIC}"
        if viewers[name] > 0 and name not in subscribed_cams:
            await ws.send(json.dumps({
                "op": "subscribe",
                "topic": cam_topic,
                "type": "sensor_msgs/msg/CompressedImage",
            }))
            subscribed_cams.add(name)
        elif viewers[name] <= 0 and name in subscribed_cams:
            await ws.send(json.dumps({"op": "unsubscribe", "topic": cam_topic}))
            subscribed_cams.discard(name)


async def _connect_loop(names: list[str]) -> None:
    global _ws
    last_seen: dict[str, float] = {}

    while _stop_event is None or not _stop_event.is_set():
        subscribed_cams: set[str] = set()
        try:
            async with websockets.connect(ROSBRIDGE_URL, max_size=8 * 1024 * 1024) as ws:
                _ws = ws
                _set_bridge_connected(True)
                log.info("rosbridge 연결됨 (%s): %s", ROSBRIDGE_URL, ", ".join(names))
                await _subscribe_base(ws, names)

                async def cam_watcher() -> None:
                    while True:
                        await _sync_camera_subs(ws, names, subscribed_cams, last_seen)
                        await asyncio.sleep(0.5)

                watcher = asyncio.create_task(cam_watcher())
                try:
                    async for raw in ws:
                        data = json.loads(raw)
                        op = data.get("op")
                        if op == "publish":
                            _handle_topic(data.get("topic", ""), data.get("msg", {}), last_seen)
                        elif op == "service_response":
                            req_id = data.get("id")
                            fut = _pending_calls.get(req_id)
                            if fut and not fut.done():
                                fut.set_result(data)
                finally:
                    watcher.cancel()
        except asyncio.CancelledError:
            break
        except Exception as exc:
            log.warning("rosbridge 연결 끊김 (%s): %s — %.1f초 후 재연결", ROSBRIDGE_URL, exc, RECONNECT_SEC)
        finally:
            _ws = None
            _set_bridge_connected(False)
            connected.clear()
            for fut in _pending_calls.values():
                if not fut.done():
                    fut.set_exception(ConnectionError("rosbridge connection closed"))

        await asyncio.sleep(RECONNECT_SEC)
