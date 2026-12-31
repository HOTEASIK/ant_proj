"""map_list 컬렉션"""
from bson import ObjectId

from ..core.database import db, to_dict
from ..models.map import Map


async def insert(doc: dict) -> dict:
    """새 맵을 저장한다."""
    doc = Map(**doc).to_doc()
    await db.map_list.insert_one(doc)
    return to_dict(doc)


async def find_latest() -> dict | None:
    """용량이 큰 pgm_file은 빼고 가져온다."""
    return to_dict(await db.map_list.find_one({}, {"pgm_file": 0}, sort=[("created_at", -1), ("_id", -1)]))


async def find_by_id(map_id: str) -> dict | None:
    """pgm 파일까지 들어 있는 맵 한 장. 없으면 None"""
    return to_dict(await db.map_list.find_one({"_id": ObjectId(map_id)}))
