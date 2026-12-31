"""성능 분석 규칙"""
from ..repositories import aruco_repository, delivery_repository


async def get(session_id: str | None, mode: str | None) -> dict:
    """인식률 = 성공 ÷ 전체 × 100. 평균 이동 시간 = 도착 - 출발의 평균."""
    query = {k: v for k, v in {"session_id": session_id, "mode": mode}.items() if v is not None}
    total = await aruco_repository.count(query)
    success = await aruco_repository.count({**query, "success": True})
    trips, avg_sec = await delivery_repository.trip_stats(query)
    return {
        "aruco_total": total,
        "aruco_success": success,
        "aruco_rate": round(success / total * 100, 1) if total else None,
        "trip_count": trips,
        "avg_trip_sec": round(avg_sec, 1) if avg_sec is not None else None,
    }
