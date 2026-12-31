"""구역 요청과 응답의 모양"""
from pydantic import model_validator

from .common import BaseModel, DocOut, Num, Text

AREA = ("x1", "y1", "x2", "y2", "area_yaw")


class ZoneIn(BaseModel):
    """직사각형의 마주 보는 두 꼭짓점(맵 좌표, m)과 기울기(rad). 정차 위치는 서버가 가운데로 정한다."""
    name: Text
    x1: Num
    y1: Num
    x2: Num
    y2: Num
    area_yaw: Num = 0


class ZonePatch(BaseModel):
    """영역을 바꾸면 정차 위치도 새 영역의 가운데로 바뀐다. 정차 위치만 따로 고칠 수도 있다."""
    name: Text = None
    x1: Num = None
    y1: Num = None
    x2: Num = None
    y2: Num = None
    area_yaw: Num = None
    stop_x: Num = None
    stop_y: Num = None
    stop_yaw: Num = None

    @model_validator(mode="after")
    def whole_area(self):
        """영역의 다섯 칸은 전부 보내거나 전부 빼야 한다."""
        if 0 < len(self.model_fields_set & set(AREA)) < len(AREA):
            raise ValueError("영역을 바꿀 때는 x1, y1, x2, y2, area_yaw를 모두 보내야 합니다")
        return self


class ZoneOut(DocOut):
    """구역 하나"""
    name: str
    # 영역을 지정하기 전에 만든 구역은 비어 있다
    x1: float | None = None
    y1: float | None = None
    x2: float | None = None
    y2: float | None = None
    area_yaw: float | None = None
    stop_x: float
    stop_y: float
    stop_yaw: float
