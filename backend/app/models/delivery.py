"""delivery_log 문서의 모양"""
from .base import Annotated, Field, Literal, Oid, SessionModel, datetime


class Delivery(SessionModel):
    """delivery_log: 배송 기록. None은 요청할 때 아직 모르는 값"""
    material_id: Oid
    quantity: Annotated[int, Field(ge=1)]
    dest_zone: Oid
    marker_id: str | None = None
    robot_id: Oid | None = None
    robot_id_2: Oid | None = None
    status: Literal["요청됨", "배정됨", "배송중", "도착", "완료", "실패", "취소"]
    requested_at: datetime
    eta_at: datetime | None = None
    departed_at: datetime | None = None
    arrived_at: datetime | None = None
    completed_at: datetime | None = None
    fail_reason: str | None = None
