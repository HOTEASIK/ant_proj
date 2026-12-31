"""맵 응답의 모양"""
from .common import BaseModel, DocOut, datetime


class MapOut(DocOut):
    """pgm_file은 용량이 커서 빼고, /api/maps/{map_id}/file 로 따로 받는다."""
    name: str
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    created_at: datetime


class MapShape(BaseModel):
    """화면에 그릴 반듯한 맵"""
    angle: float  # 맵이 기울어진 각도 (rad)
    rings: list[list[tuple[float, float]]]  # 맵을 -angle만큼 돌려 똑바로 세운 바닥 테두리 (m)
