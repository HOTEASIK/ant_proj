"""zone_list 문서의 모양"""
from .base import SessionModel


class Zone(SessionModel):
    """zone_list: 맵에서 지정한 직사각형 구역과 정차 위치. 좌표는 모두 맵 좌표(m)"""
    name: str
    x1: float  # 직사각형의 마주 보는 두 꼭짓점
    y1: float
    x2: float
    y2: float
    area_yaw: float  # 직사각형이 기울어진 각도 (rad)
    stop_x: float
    stop_y: float
    stop_yaw: float
