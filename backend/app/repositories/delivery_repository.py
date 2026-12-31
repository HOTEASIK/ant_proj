"""delivery_log 컬렉션"""
from bson import ObjectId
from pymongo import ReturnDocument

from ..core.database import db, to_dict
from ..models.delivery import Delivery


async def insert(doc: dict) -> dict:
    """새 배송을 저장하고 id를 붙여 돌려준다."""
    doc = Delivery(**doc).to_doc()
    await db.delivery_log.insert_one(doc)
    return to_dict(doc)


async def find_many(query: dict, limit: int) -> list[dict]:
    """최근 요청 순"""
    return [to_dict(d) async for d in db.delivery_log.find(query)
            .sort([("requested_at", -1), ("_id", -1)]).limit(limit)]


async def find_waiting() -> dict | None:
    """가장 먼저 요청된, 아직 로봇이 없는 배송"""
    return to_dict(await db.delivery_log.find_one(
        {"status": "요청됨"}, sort=[("requested_at", 1), ("_id", 1)]))


async def find_active() -> list[dict]:
    """로봇이 붙잡혀 있는 배송"""
    return [to_dict(d) async for d in db.delivery_log.find(
        {"status": {"$in": ["배정됨", "배송중", "도착"]}})]


async def is_zone_in_use(zone_id: str) -> bool:
    """이 구역으로 가야 하는, 아직 끝나지 않은 배송이 있는지"""
    return await db.delivery_log.find_one(
        {"dest_zone": ObjectId(zone_id), "status": {"$in": ["요청됨", "배정됨", "배송중", "도착"]}}) is not None


async def find_by_id(delivery_id: str) -> dict | None:
    """배송 한 건. 없으면 None"""
    return to_dict(await db.delivery_log.find_one({"_id": ObjectId(delivery_id)}))


async def update(delivery_id: str, changes: dict) -> dict | None:
    """바꿀 칸만 고치고, 고친 뒤의 문서를 돌려준다. 없으면 None"""
    return to_dict(await db.delivery_log.find_one_and_update(
        {"_id": ObjectId(delivery_id)}, {"$set": Delivery.to_changes(changes)},
        return_document=ReturnDocument.AFTER))


async def trip_stats(query: dict) -> tuple[int, float | None]:
    """(출발과 도착이 모두 기록된 배송 수, 평균 이동 시간 초)"""
    cursor = await db.delivery_log.aggregate([
        {"$match": {**query, "departed_at": {"$type": "date"}, "arrived_at": {"$type": "date"}}},
        {"$group": {"_id": None, "count": {"$sum": 1},
                    "avg_ms": {"$avg": {"$subtract": ["$arrived_at", "$departed_at"]}}}},
    ])
    rows = await cursor.to_list()
    return (rows[0]["count"], rows[0]["avg_ms"] / 1000) if rows else (0, None)
