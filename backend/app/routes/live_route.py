"""실시간 화면용 WebSocket. /docs에는 나오지 않는다."""
from collections.abc import AsyncIterator, Callable
from contextlib import aclosing

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from fastapi.encoders import jsonable_encoder

from ..core.exceptions import AppError
from ..services import live_service as service

router = APIRouter(prefix="/ws")


async def stream(ws: WebSocket, source: Callable[..., AsyncIterator[dict]], *args):
    """서비스가 내놓는 값을 하나씩 화면으로 보낸다."""
    await ws.accept()
    try:
        async with aclosing(source(*args)) as items:
            async for data in items:
                if isinstance(data, bytes):
                    await ws.send_bytes(data)
                else:
                    await ws.send_json(jsonable_encoder(data))
    except AppError as e:
        await ws.send_json({"detail": e.detail})
        await ws.close()
    except WebSocketDisconnect:
        pass  # 화면을 닫은 것


@router.websocket("/state")
async def worker_state(ws: WebSocket, marker_id: str):
    """② 작업자 화면: 내 배송 상태와 예상 도착 시각. 예: /ws/state?marker_id=3"""
    await stream(ws, service.worker_state, marker_id)


@router.websocket("/cctv")
async def cctv(ws: WebSocket):
    """③ 작업자 화면: 웹캠 영상과 로봇 좌표"""
    await stream(ws, service.cctv)


@router.websocket("/camera/{name}")
async def camera(ws: WebSocket, name: str):
    """관리자 화면: 로봇 카메라. 사진은 바이트로, 영상이 끊기면 {"detail": ...}로 보낸다"""
    await stream(ws, service.camera, name)


@router.websocket("/admin")
async def admin(ws: WebSocket):
    """⑥ ⑦ 관리자 화면: 로봇 상태와 자재 재고"""
    await stream(ws, service.admin)
