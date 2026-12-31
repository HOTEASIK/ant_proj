"""/api/analytics 주소. 계산은 analytics_service가 한다."""
from fastapi import APIRouter

from ..schemas.analytics import AnalyticsOut
from ..schemas.common import Mode, SessionId
from ..services import analytics_service as service

router = APIRouter(prefix="/analytics", tags=["성능 분석"])


@router.get("", summary="⑨ ArUco 인식률, 평균 이동 시간")
async def get_analytics(session_id: SessionId | None = None, mode: Mode | None = None) -> AnalyticsOut:
    """세션이나 모드를 안 보내면 전체 기록으로 계산한다."""
    return await service.get(session_id, mode)
