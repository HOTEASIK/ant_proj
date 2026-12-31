"""로봇 요청과 응답의 모양"""
from .common import Annotated, BaseModel, DocOut, Field, Literal, Text, datetime

RobotState = Literal["대기", "배송중", "복귀중", "충전중", "오류"]


class RobotOut(DocOut):
    """로봇 한 대의 상태"""
    name: str
    state: RobotState
    emergency_stop: bool
    battery: float
    pos_x: float
    pos_y: float
    updated_at: datetime


RobotName = Annotated[Text | None, Field(description="로봇 이름. 생략하면 모든 로봇")]


class StopIn(BaseModel):
    """비상정지"""
    requested_by: Annotated[Text, Field(description="누른 인부의 ArUco 번호 또는 관리자 이름")]
    name: RobotName = None


class ReleaseIn(BaseModel):
    """비상정지 해제"""
    approved_by: Annotated[Text, Field(description="해제한 사람 (작업자 또는 관리자)")]
    name: RobotName = None


class StopOut(BaseModel):
    """비상정지와 해제의 결과"""
    done: list[str]  # 처리한 로봇
    failed: list[str]  # 응답이 없거나 거절한 로봇
    robot_connected: bool  # false면 로봇(ROS) 연결 전이라 실제 로봇에는 전달되지 않았다
