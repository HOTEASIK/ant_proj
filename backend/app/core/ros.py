"""PC4 rosbridge_server(WebSocket JSON)를 통해 로봇(ROS 2)으로 명령을 보내는 곳.

로봇이 accepted=false / success=false로 답하면 AppError(409, reason),
rosbridge 미연결 또는 타임아웃 시 AppError(502, ...)를 낸다.
"""
import asyncio
import logging

from . import ros_feed
from .exceptions import AppError

log = logging.getLogger("uvicorn.error")

# ros_feed의 WebSocket 연결 상태에 따라 자동으로 True/False가 전환된다
CONNECTED = False


async def call(robots: list[str], service: str, **request) -> None:
    """mission/... 과 safety/... 는 로봇마다 하나씩(/robot4/mission/call) 호출한다."""
    names = [f"/{r}/{service}" for r in robots]
    if not CONNECTED:
        log.warning("[rosbridge 미연결, 보내지 않음] %s %s", ", ".join(names), request)
        return

    for srv_name in names:
        try:
            resp = await ros_feed.call_service(srv_name, request, timeout=2.0)
        except (ConnectionError, asyncio.TimeoutError) as exc:
            raise AppError(502, f"로봇 응답 시간 초과 또는 연결 끊김 ({srv_name})") from exc

        if not resp.get("result", True):
            raise AppError(502, f"ROS 서비스 호출 실패 ({srv_name})")

        values = resp.get("values") or {}
        if values.get("accepted") is False or values.get("success") is False:
            reason = values.get("reason") or values.get("message") or "로봇이 요청을 거절했습니다"
            raise AppError(409, reason)


async def publish_mode(mode: str) -> None:
    """/system/mode 토픽을 rosbridge로 발행한다."""
    if not CONNECTED:
        log.warning("[rosbridge 미연결, 보내지 않음] /system/mode %s", mode)
        return
    try:
        await ros_feed.send_json({
            "op": "publish",
            "topic": "/system/mode",
            "msg": {"data": mode},
        })
    except ConnectionError as exc:
        log.warning("/system/mode 발행 실패: %s", exc)
