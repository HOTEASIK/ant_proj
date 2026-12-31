"""worker_list 문서의 모양"""
from .base import Literal, SessionModel


class Worker(SessionModel):
    """worker_list: 인부. worker_id는 중복될 수 없다 (고유 인덱스)"""
    worker_id: int
    name: str
    marker_id: str
    role: Literal["작업자", "관리자"] = "작업자"  # 관리자만 관리자 화면에 들어간다
