"""zone_list 컬렉션"""
from bson import ObjectId
from pymongo import ReturnDocument

from ..core.database import db, to_dict
from ..models.zone import Zone


async def insert(doc: dict) -> dict:
    """새 구역을 저장한다."""
    doc = Zone(**doc).to_doc()
    await db.zone_list.insert_one(doc)
    return to_dict(doc)


async def find_all() -> list[dict]:
    """모든 구역, 이름순"""
    return [to_dict(d) async for d in db.zone_list.find().sort("name", 1)]


async def find_by_id(zone_id: str) -> dict | None:
    """구역 하나. 없으면 None"""
    return to_dict(await db.zone_list.find_one({"_id": ObjectId(zone_id)}))


async def find_by_name(name: str) -> dict | None:
    """이름이 같은 구역. 없으면 None"""
    return to_dict(await db.zone_list.find_one({"name": name}))


async def delete(zone_id: str) -> bool:
    """구역을 지운다."""
    return (await db.zone_list.delete_one({"_id": ObjectId(zone_id)})).deleted_count == 1


async def update(zone_id: str, changes: dict) -> dict | None:
    """바꿀 칸만 고치고, 고친 뒤의 문서를 돌려준다. 없으면 None"""
    return to_dict(await db.zone_list.find_one_and_update(
        {"_id": ObjectId(zone_id)}, {"$set": Zone.to_changes(changes)}, return_document=ReturnDocument.AFTER))
