"""맵 규칙: 저장, 화면용 모양, 설 수 있는 자리 확인. 그림 계산은 map_shape가 한다."""
import asyncio

from ..core.database import now
from ..core.exceptions import AppError
from ..repositories import map_repository
from . import map_shape, mode_service

MAX_BYTES = 15 * 1024 * 1024  # MongoDB 문서 하나가 16MB를 넘을 수 없다


async def get_latest() -> dict:
    """가장 최근 맵. 없으면 404"""
    doc = await map_repository.find_latest()
    if doc is None:
        raise AppError(404, "저장된 맵이 없습니다")
    return doc


async def get_shape(map_id: str) -> dict:
    """화면에 그릴 반듯한 테두리"""
    doc = await _get(map_id)
    # 계산하는 동안 서버가 멈추지 않도록 다른 스레드에서 한다
    return await asyncio.to_thread(map_shape.draw, *_picture(doc))


async def can_stand(x: float, y: float) -> bool:
    """가장 최근 맵에서 로봇이 서 있을 수 있는 자리인지. 맵이 없으면 확인할 수 없으니 True."""
    doc = await map_repository.find_latest()
    if doc is None:
        return True
    doc = await _get(doc["id"])
    return await asyncio.to_thread(map_shape.can_stand, x, y, *_picture(doc))


def _picture(doc: dict) -> tuple:
    """map_shape의 함수들이 받는 순서대로 값을 꺼낸다."""
    return (bytes(doc["pgm_file"]), doc["resolution"], doc["origin_x"], doc["origin_y"], doc["origin_yaw"])


async def get_file(map_id: str) -> bytes:
    """원본 pgm 파일"""
    return bytes((await _get(map_id))["pgm_file"])


async def _get(map_id: str) -> dict:
    """맵 한 장. 없으면 404"""
    doc = await map_repository.find_by_id(map_id)
    if doc is None:
        raise AppError(404, "맵을 찾을 수 없습니다")
    return doc


async def create(name: str, resolution: float, origin_x: float, origin_y: float, origin_yaw: float,
           pgm_file: bytes) -> dict:
    """맵을 저장한다. 크기와 파일 종류를 먼저 확인한다."""
    if len(pgm_file) > MAX_BYTES:
        raise AppError(413, "pgm 파일은 15MB 이하여야 합니다")
    if pgm_file[:2] not in (b"P5", b"P2"):  # pgm 파일은 항상 이 글자로 시작한다
        raise AppError(400, "pgm 파일이 아닙니다")
    return await map_repository.insert({
        **await mode_service.session_fields(), "name": name, "pgm_file": pgm_file,
        "resolution": resolution, "origin_x": origin_x, "origin_y": origin_y,
        "origin_yaw": origin_yaw, "created_at": now()})
