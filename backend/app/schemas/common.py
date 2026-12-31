"""여러 스키마가 같이 쓰는 타입"""
from datetime import datetime
from typing import Annotated, Literal

from pydantic import BaseModel, Field, FiniteFloat, StringConstraints

Id = Annotated[str, StringConstraints(pattern=r"^[0-9a-fA-F]{24}$")]  # MongoDB _id
Text = Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=200)]
SessionId = Annotated[str, StringConstraints(pattern=r"^[0-9]{4}-[0-9]{2}-[0-9]{2}$")]
Mode = Literal["낮", "밤"]
Num = FiniteFloat
Positive = Annotated[FiniteFloat, Field(ge=0)]
Count = Annotated[int, Field(ge=0, le=2_147_483_647)]  # MongoDB int 범위


class DocOut(BaseModel):
    """material_list를 뺀 모든 컬렉션에 공통으로 있는 필드."""
    id: str
    session_id: str
    mode: Mode


__all__ = ["Annotated", "BaseModel", "Count", "DocOut", "Field", "Id", "Literal", "Mode", "Num",
           "Positive", "SessionId", "Text", "datetime"]
