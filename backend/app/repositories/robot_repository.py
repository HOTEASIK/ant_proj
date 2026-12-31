"""turtle_status 컬렉션"""
from datetime import datetime

from bson import ObjectId
from pymongo import ReturnDocument

from ..core.database import db, to_dict
from ..models.robot import TurtleStatus


async def find_all() -> list[dict]:
    """모든 로봇의 현재 상태, 이름순"""
    return [to_dict(d) async for d in db.turtle_status.find().sort("name", 1)]


async def find_by_ids(robot_ids: list[str]) -> list[dict]:
    """id가 목록에 있는 로봇들"""
    return [to_dict(d) async for d in db.turtle_status.find(
        {"_id": {"$in": [ObjectId(i) for i in robot_ids]}}).sort("name", 1)]


async def find_ready(min_battery: float, updated_after: datetime, busy_ids: list[str]) -> list[dict]:
    """새 배송을 받을 수 있는 로봇"""
    return [to_dict(d) async for d in db.turtle_status.find({
        "_id": {"$nin": [ObjectId(i) for i in busy_ids]},
        "state": "대기",
        "emergency_stop": False,
        "battery": {"$gte": min_battery},
        "updated_at": {"$gte": updated_after},
    }).sort("name", 1)]


async def set_emergency_stop(name: str, stopped: bool) -> dict | None:
    """비상정지 여부만 바꾼다. updated_at은 로봇에게서 마지막으로 받은 시각이라 그대로 둔다."""
    return to_dict(await db.turtle_status.find_one_and_update(
        {"name": name}, {"$set": TurtleStatus.to_changes({"emergency_stop": stopped})},
        return_document=ReturnDocument.AFTER))


async def upsert_by_name(name: str, doc: dict) -> dict | None:
    """덮어쓰고, 덮어쓰기 전 문서를 돌려준다. 처음이면 None."""
    return to_dict(await db.turtle_status.find_one_and_update(
        {"name": name}, {"$set": TurtleStatus(**doc).to_doc()}, upsert=True,
        return_document=ReturnDocument.BEFORE))
