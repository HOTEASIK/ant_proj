"""mode_log 컬렉션"""
from ..core.database import db, to_dict
from ..models.mode import ModeLog


async def insert(doc: dict) -> dict:
    """모드 전환 기록을 저장한다."""
    doc = ModeLog(**doc).to_doc()
    await db.mode_log.insert_one(doc)
    return to_dict(doc)


async def find_latest() -> dict | None:
    """가장 최근 전환 기록. 지금의 모드와 세션이다. 없으면 None"""
    return to_dict(await db.mode_log.find_one(sort=[("changed_at", -1), ("_id", -1)]))
