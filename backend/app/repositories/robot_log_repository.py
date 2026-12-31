"""turtle_status_log 컬렉션"""
from ..core.database import db, to_dict
from ..models.robot import TurtleStatusLog


async def insert(doc: dict) -> dict:
    """로봇 상태 기록을 하나 추가한다."""
    doc = TurtleStatusLog(**doc).to_doc()
    await db.turtle_status_log.insert_one(doc)
    return to_dict(doc)


async def find_many(query: dict, limit: int) -> list[dict]:
    """조건에 맞는 기록, 최근 순"""
    return [to_dict(d) async for d in db.turtle_status_log.find(query)
            .sort([("updated_at", -1), ("_id", -1)]).limit(limit)]
