"""배송 요청과 응답의 모양"""
from .common import Annotated, BaseModel, DocOut, Field, Id, Literal, Text, datetime

DeliveryStatus = Literal["요청됨", "배정됨", "배송중", "도착", "완료", "실패", "취소"]
# ROS의 ItemQuantity.quantity가 uint8이라 255까지만 보낼 수 있다
Quantity = Annotated[int, Field(ge=1, le=255)]


class DeliveryIn(BaseModel):
    """터틀봇 호출"""
    material_id: Id
    quantity: Quantity
    dest_zone: Id
    marker_id: Annotated[Text | None, Field(description="요청한 인부의 ArUco 번호. 밤에는 생략 가능")] = None


class DeliveryOut(DocOut):
    """배송 한 건"""
    material_id: str
    quantity: int
    dest_zone: str
    marker_id: str | None = None
    robot_id: str | None = None
    robot_id_2: str | None = None
    status: DeliveryStatus
    requested_at: datetime
    eta_at: datetime | None = None
    departed_at: datetime | None = None
    arrived_at: datetime | None = None
    completed_at: datetime | None = None
    fail_reason: str | None = None


class LoadIn(BaseModel):
    """적재 확인"""
    operator: Annotated[Text, Field(description="적재 담당자")]
    quantity: Annotated[Quantity, Field(description="실제로 실은 수량")]
    allow_short: Annotated[bool, Field(description="모자란 채로 출발해도 되면 true")] = False


class ZoneConfirmIn(BaseModel):
    """지금 있는 구역 확인"""
    marker_id: Annotated[Text, Field(description="누른 인부의 ArUco 번호")]
    zone_id: Annotated[Id, Field(description="지금 있는 구역")]


class WorkerActionIn(BaseModel):
    """요청한 인부가 누르는 버튼"""
    marker_id: Annotated[Text, Field(description="누른 인부의 ArUco 번호")]


class UnloadIn(BaseModel):
    """짐 내림 확인"""
    operator: Annotated[Text, Field(description="적재 담당자")]


class CancelIn(BaseModel):
    """배송 취소"""
    requested_by: Annotated[Text, Field(description="취소한 인부의 ArUco 번호 또는 관리자 이름")]


class ResumeIn(BaseModel):
    """멈춘 로봇 재개 승인"""
    approved_by: Annotated[Text, Field(description="승인한 관리자")]
