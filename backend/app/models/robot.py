"""turtle_status, turtle_status_log 문서의 모양"""
from .base import Annotated, Field, Literal, SessionModel, datetime


class TurtleStatus(SessionModel):
    """turtle_status: 로봇의 현재 상태. 로봇당 1개, 덮어쓰기"""
    name: str
    state: Literal["대기", "배송중", "복귀중", "충전중", "오류"]
    emergency_stop: bool
    battery: Annotated[float, Field(ge=0, le=100)]
    pos_x: float
    pos_y: float
    updated_at: datetime


class TurtleStatusLog(TurtleStatus):
    """turtle_status_log: 로봇 상태 기록. 이벤트가 생길 때마다 1개"""
