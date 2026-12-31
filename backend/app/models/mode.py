"""mode_log 문서의 모양"""
from .base import SessionModel, datetime


class ModeLog(SessionModel):
    """mode_log: 낮/밤 전환 기록. 가장 최근 문서가 현재 모드"""
    changed_at: datetime
    changed_by: str
