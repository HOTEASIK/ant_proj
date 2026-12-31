"""모델이 같이 쓰는 타입과 부모 클래스.

모델은 DB에 저장되는 문서의 모양이다 (API로 주고받는 모양은 schemas).
core/config.py의 COLLECTIONS 규칙과 같아야 하며, 어긋나면 tests/test_models.py가 실패한다.
"""
from datetime import datetime
from typing import Annotated, Literal

from bson import ObjectId
from pydantic import BaseModel, BeforeValidator, ConfigDict, Field

# 다른 문서를 가리키는 _id. 문자열로 받아도 ObjectId로 바꿔 저장한다
Oid = Annotated[ObjectId, BeforeValidator(lambda v: ObjectId(v) if isinstance(v, str) else v)]
Mode = Literal["낮", "밤"]
SessionId = Annotated[str, Field(pattern=r"^[0-9]{4}-[0-9]{2}-[0-9]{2}$")]
NotNegative = Annotated[float, Field(ge=0)]


class Part(BaseModel):
    """문서 안에 들어가는 작은 묶음 (property 등)"""
    model_config = ConfigDict(extra="forbid")


class Model(BaseModel):
    """_id는 MongoDB가 만들어 주므로 적지 않는다."""
    model_config = ConfigDict(extra="forbid", arbitrary_types_allowed=True, validate_assignment=True)

    def to_doc(self) -> dict:
        """저장할 문서. 넣지 않은 칸은 빠진다."""
        return self.model_dump(exclude_unset=True)

    @classmethod
    def to_changes(cls, changes: dict) -> dict:
        """일부 칸만 고칠 때. 바꿀 칸만 모델의 규칙으로 검사한다."""
        doc = cls.model_construct()
        for key, value in changes.items():
            setattr(doc, key, value)
        return doc.model_dump(include=set(changes), exclude_unset=True)


class SessionModel(Model):
    """material_list를 뺀 모든 컬렉션에 있는 칸"""
    session_id: SessionId
    mode: Mode


__all__ = ["Annotated", "Field", "Literal", "Mode", "Model", "NotNegative", "Oid", "Part",
           "SessionModel", "datetime"]
