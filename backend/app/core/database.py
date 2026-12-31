"""MongoDB 비동기 연결과 레포지토리들이 같이 쓰는 함수."""
from datetime import datetime

from bson import ObjectId
from pymongo import AsyncMongoClient

from .config import COLLECTIONS, DB_NAME, KST, MONGO_URL

client = AsyncMongoClient(MONGO_URL, tz_aware=True, tzinfo=KST, serverSelectionTimeoutMS=3000)
db = client[DB_NAME]


async def create_collections() -> None:
    """없는 컬렉션만 config의 규칙으로 만든다. 이미 있는 컬렉션의 데이터와 규칙은 건드리지 않는다."""
    existing = await db.list_collection_names()
    for name, validator in COLLECTIONS.items():
        if name not in existing:
            await db.create_collection(name, validator=validator)
    # 같은 인부 ID를 두 번 등록할 수 없다. 이미 있으면 아무 일도 하지 않는다
    await db.worker_list.create_index("worker_id", unique=True)


def now() -> datetime:
    """한국 시각으로 지금. DB에 저장되는 값과 같도록 밀리초까지만 남긴다."""
    at = datetime.now(KST)
    return at.replace(microsecond=at.microsecond // 1000 * 1000)  # MongoDB는 밀리초까지만 저장한다


def to_dict(doc: dict | None) -> dict | None:
    """DB 문서를 API 모양으로: _id는 id로, ObjectId는 문자열로."""
    if doc is None:
        return None
    return {"id" if k == "_id" else k: str(v) if isinstance(v, ObjectId) else v for k, v in doc.items()}
