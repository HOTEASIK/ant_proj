"""WebSocket으로 계속 보낼 값. 연결과 전송은 routes/live_route.py가 한다."""
import asyncio
import time
from collections.abc import AsyncIterator, Awaitable, Callable

from pymongo.errors import ConnectionFailure

from ..core import ros_feed
from ..core.exceptions import DB_DOWN, AppError
from ..repositories import (delivery_repository, material_repository, mode_repository,
                            robot_repository, worker_repository)

CAMERA_QUIET_SEC = 2  # 이 시간 동안 새 사진이 없으면 화면에 알린다


async def _every(seconds: float, snapshot: Callable[[], Awaitable[dict]]) -> AsyncIterator[dict]:
    """seconds초마다 snapshot()의 값을 하나씩 내놓는다."""
    while True:
        try:
            data = await snapshot()
        except ConnectionFailure:  # DB가 잠깐 꺼져도 연결을 끊지 않고 알린다
            data = {"detail": DB_DOWN}
        yield data
        await asyncio.sleep(seconds)


def worker_state(marker_id: str) -> AsyncIterator[dict]:
    """이번 세션에서 내가 요청한 배송, 최근 순 10건"""
    async def snapshot() -> dict:
        if await worker_repository.find_by_marker_id(marker_id) is None:
            raise AppError(404, "등록되지 않은 marker_id입니다")
        mode = await mode_repository.find_latest()
        if mode is None:
            return {"deliveries": []}
        return {"deliveries": await delivery_repository.find_many(
            {"session_id": mode["session_id"], "marker_id": marker_id}, 10)}
    return _every(1, snapshot)


def cctv() -> AsyncIterator[dict]:
    """로봇 좌표. 웹캠 노드가 연결되면 image에 영상을 넣는다."""
    async def snapshot() -> dict:
        keys = ("id", "name", "pos_x", "pos_y", "pos_yaw", "connected", "moving", "docked", "emergency_stop", "updated_at")
        return {"image": None, "robots": [{k: r[k] for k in keys} for r in await _robots()]}
    return _every(0.5, snapshot)


async def _robots() -> list[dict]:
    """DB의 로봇 상태에 실시간 위치, 움직임, 도킹 여부를 붙인다. 받은 적이 없으면 None (DB의 옛 위치는 쓰지 않는다)."""
    nowhere = {"pos_x": None, "pos_y": None, "pos_yaw": None}
    return [{**r, **ros_feed.poses.get(r["name"], nowhere), "connected": r["name"] in ros_feed.connected,
             "moving": ros_feed.moving(r["name"]), "docked": ros_feed.docked(r["name"])}
            for r in await robot_repository.find_all()]


async def camera(name: str) -> AsyncIterator[bytes | dict]:
    """로봇 카메라 사진을 새로 올 때마다 한 장씩. 화면이 느리면 밀린 사진은 건너뛴다."""
    if name not in [r["name"] for r in await robot_repository.find_all()]:
        raise AppError(404, "로봇을 찾을 수 없습니다")
    ros_feed.viewers[name] += 1
    try:
        sent, quiet_since = 0.0, time.monotonic()
        while True:
            at, picture = ros_feed.frames.get(name, (0.0, b""))
            if at > sent and time.monotonic() - at < CAMERA_QUIET_SEC:
                sent, quiet_since = at, time.monotonic()
                yield picture
            elif time.monotonic() - quiet_since > CAMERA_QUIET_SEC:
                quiet_since = time.monotonic()
                yield {"detail": "카메라 영상이 오지 않습니다"}
            await asyncio.sleep(0.03)
    finally:
        ros_feed.viewers[name] -= 1


def admin() -> AsyncIterator[dict]:
    """관리자 화면: 모드, 로봇 상태, 자재 재고. 1초마다"""
    async def snapshot() -> dict:
        return {"mode": await mode_repository.find_latest(),
                "robots": await _robots(),
                # geometry는 크고 화면에 쓰지 않으므로 뺀다
                "materials": [{k: v for k, v in m.items() if k != "geometry"}
                              for m in await material_repository.find_all()]}
    return _every(1, snapshot)
