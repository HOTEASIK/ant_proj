"""worker_list 컬렉션"""
from pymongo import ReturnDocument

from ..core.database import db, to_dict
from ..models.worker import Worker


async def insert(doc: dict) -> dict:
    """새 인부를 저장한다."""
    doc = Worker(**doc).to_doc()
    await db.worker_list.insert_one(doc)
    return to_dict(doc)


async def find_all() -> list[dict]:
    """모든 인부, 인부 ID순"""
    return [to_dict(d) async for d in db.worker_list.find().sort("worker_id", 1)]


async def find_by_worker_id(worker_id: int) -> dict | None:
    """인부 ID로 찾는다. 없으면 None"""
    return to_dict(await db.worker_list.find_one({"worker_id": worker_id}))


async def find_by_marker_id(marker_id: str) -> dict | None:
    """ArUco 번호로 찾는다. 없으면 None"""
    return to_dict(await db.worker_list.find_one({"marker_id": marker_id}))


async def update(worker_id: int, changes: dict) -> dict | None:
    """바꿀 칸만 고치고, 고친 뒤의 문서를 돌려준다. 없으면 None"""
    return to_dict(await db.worker_list.find_one_and_update(
        {"worker_id": worker_id}, {"$set": Worker.to_changes(changes)}, return_document=ReturnDocument.AFTER))
