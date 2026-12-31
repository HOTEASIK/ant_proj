"""모드 요청과 응답의 모양"""
from .common import BaseModel, DocOut, Mode, Text, datetime


class ModeIn(BaseModel):
    """모드 전환"""
    mode: Mode
    changed_by: Text


class ModeOut(DocOut):
    """현재 모드와 세션"""
    changed_at: datetime
    changed_by: str
