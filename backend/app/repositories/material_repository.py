"""material_list 컬렉션"""
from bson import ObjectId
from pymongo import ReturnDocument

from ..core.database import db, to_dict
from ..models.material import Material


async def insert(doc: dict) -> dict:
    """새 자재를 저장한다."""
    doc = Material(**doc).to_doc()
    await db.material_list.insert_one(doc)
    return to_dict(doc)


async def find_all() -> list[dict]:
    """모든 자재, 이름순"""
    return [to_dict(d) async for d in db.material_list.find().sort("name", 1)]


async def find_by_id(material_id: str) -> dict | None:
    """자재 하나. 없으면 None"""
    return to_dict(await db.material_list.find_one({"_id": ObjectId(material_id)}))


async def update(material_id: str, changes: dict) -> dict | None:
    """바꿀 칸만 고치고, 고친 뒤의 문서를 돌려준다. 없으면 None"""
    return to_dict(await db.material_list.find_one_and_update(
        {"_id": ObjectId(material_id)}, {"$set": Material.to_changes(changes)}, return_document=ReturnDocument.AFTER))


async def change_stock(material_id: str, amount: int) -> bool:
    """available_qty를 amount만큼 바꾼다. 재고가 모자라면 바꾸지 않고 False.
    동시에 요청해도 안전하도록 확인과 차감을 update_one 한 번으로 한다.
    되돌릴 때는 total_qty를 넘지 않게 한다.
    """
    result = await db.material_list.update_one(
        {"_id": ObjectId(material_id), "available_qty": {"$gte": -amount}},
        [{"$set": {"available_qty": {
            "$min": ["$total_qty", {"$add": ["$available_qty", amount]}]}}}])
    return result.matched_count == 1
