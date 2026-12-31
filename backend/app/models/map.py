"""map_list 문서의 모양"""
from .base import SessionModel, datetime


class Map(SessionModel):
    """map_list: 맵 파일(pgm)"""
    name: str
    pgm_file: bytes
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    created_at: datetime
