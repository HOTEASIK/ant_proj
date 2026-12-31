"""aruco_log 컬렉션"""
from ..core.database import db


async def count(query: dict) -> int:
    """조건에 맞는 스캔 기록의 개수"""
    return await db.aruco_log.count_documents(query)
