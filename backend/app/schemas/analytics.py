"""성능 분석 응답의 모양"""
from .common import BaseModel


class AnalyticsOut(BaseModel):
    """기록이 없으면 비율과 평균은 null"""
    aruco_total: int
    aruco_success: int
    aruco_rate: float | None  # %, 스캔 기록이 없으면 null
    trip_count: int
    avg_trip_sec: float | None  # 도착 - 출발의 평균(초), 기록이 없으면 null
