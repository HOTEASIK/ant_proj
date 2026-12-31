"""낮/밤 모드와 세션 규칙"""
import asyncio
from datetime import timedelta

from ..core import ros
from ..core.database import now
from ..core.exceptions import AppError
from ..repositories import mode_repository
from ..schemas.mode import ModeIn

LOCK = asyncio.Lock()


async def get_current() -> dict:
    """mode_log의 가장 최근 문서"""
    latest = await mode_repository.find_latest()
    if latest is None:
        raise AppError(404, "아직 모드를 정한 기록이 없습니다. 먼저 POST /api/mode로 정하세요")
    return latest


async def change(body: ModeIn) -> dict:
    """낮: 그날 날짜로 새 session_id. 밤: 기존 session_id 유지."""
    async with LOCK:
        latest, at = await mode_repository.find_latest(), now()
        if body.mode == "밤" and latest:
            session_id = latest["session_id"]
        else:
            # 기록이 하나도 없는데 새벽에 밤 모드로 시작하면 전날 세션이다
            day = at - timedelta(days=1) if body.mode == "밤" and at.hour < 6 else at
            session_id = day.strftime("%Y-%m-%d")
        if latest and (latest["mode"], latest["session_id"]) == (body.mode, session_id):
            raise AppError(409, f"이미 {body.mode} 모드입니다")
        doc = await mode_repository.insert({"session_id": session_id, "mode": body.mode,
                                      "changed_at": at, "changed_by": body.changed_by})
    await ros.publish_mode(body.mode)
    return doc


async def session_fields() -> dict:
    """다른 서비스가 문서를 저장할 때 넣을 {"session_id": ..., "mode": ...}. 자재는 mode만 쓴다."""
    latest = await mode_repository.find_latest()
    if latest is None:
        raise AppError(409, "아직 시작된 세션이 없습니다. 먼저 POST /api/mode로 모드를 정하세요")
    return {"session_id": latest["session_id"], "mode": latest["mode"]}
