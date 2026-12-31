"""인부와 로그인의 모양"""
from .common import BaseModel, Count, DocOut, Literal, Text

Role = Literal["작업자", "관리자"]


class LoginIn(BaseModel):
    """로그인"""
    worker_id: Count
    name: Text


class WorkerIn(BaseModel):
    """인부 등록"""
    worker_id: Count
    name: Text
    marker_id: Text
    role: Role = "작업자"


class WorkerPatch(BaseModel):
    """인부 수정. 보낸 칸만 바꾼다."""
    name: Text = None
    marker_id: Text = None
    role: Role = None


class WorkerOut(DocOut, WorkerIn):
    """인부 한 명"""
    pass
