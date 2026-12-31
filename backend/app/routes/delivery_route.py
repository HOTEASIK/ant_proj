"""/api/deliveries 주소. 규칙은 delivery_service에 있다."""
from typing import Annotated

from fastapi import APIRouter, Query

from ..schemas.common import Id, Mode, SessionId
from ..schemas.delivery import (CancelIn, DeliveryIn, DeliveryOut, DeliveryStatus, LoadIn, ResumeIn,
                                UnloadIn, WorkerActionIn, ZoneConfirmIn)
from ..services import delivery_service as service

router = APIRouter(prefix="/deliveries", tags=["배송"])


@router.post("", status_code=201, summary="① ⑤ 터틀봇 호출, 보충 신청")
async def create_delivery(body: DeliveryIn) -> DeliveryOut:
    """재고를 빼고 접수한 뒤 쉬는 로봇이 있으면 바로 배정한다."""
    return await service.create(body)


@router.get("", summary="⑧ 배송 기록")
async def list_deliveries(
    session_id: SessionId | None = None,
    mode: Mode | None = None,
    status: DeliveryStatus | None = None,
    marker_id: str | None = None,
    limit: Annotated[int, Query(ge=1, le=500)] = 100,
) -> list[DeliveryOut]:
    """보낸 조건에 맞는 배송만, 최근 순"""
    return await service.get_list(session_id, mode, status, marker_id, limit)


@router.get("/{delivery_id}", summary="배송 한 건")
async def get_delivery(delivery_id: Id) -> DeliveryOut:
    """없는 id면 404"""
    return await service.get(delivery_id)


@router.post("/{delivery_id}/load", summary="적재 확인 (적재 담당)")
async def confirm_load(delivery_id: Id, body: LoadIn) -> DeliveryOut:
    """'배정됨'에서만. 모자라게 실었으면 allow_short가 필요하다."""
    return await service.confirm_load(delivery_id, body)


@router.post("/{delivery_id}/zone", summary="지금 있는 구역 확인 (작업자)")
async def confirm_zone(delivery_id: Id, body: ZoneConfirmIn) -> DeliveryOut:
    """'배정됨', '배송중'에서만. 목적지를 바꾼다."""
    return await service.confirm_zone(delivery_id, body)


@router.post("/{delivery_id}/complete", summary="② 수령 확인 (작업자)")
async def complete(delivery_id: Id, body: WorkerActionIn) -> DeliveryOut:
    """'도착'에서만. 요청한 인부만 누를 수 있다."""
    return await service.complete(delivery_id, body)


@router.post("/{delivery_id}/hold", summary="아직 내리는 중, 출발 보류 (작업자)")
async def hold_departure(delivery_id: Id, body: WorkerActionIn) -> DeliveryOut:
    """'도착', '완료'에서만. 상태는 바뀌지 않는다."""
    return await service.hold_departure(delivery_id, body)


@router.post("/{delivery_id}/unload", summary="짐 내림 확인")
async def confirm_unload(delivery_id: Id, body: UnloadIn) -> DeliveryOut:
    """'도착'이면 완료로 바꾼다."""
    return await service.confirm_unload(delivery_id, body)


@router.post("/{delivery_id}/cancel", summary="배송 취소")
async def cancel(delivery_id: Id, body: CancelIn) -> DeliveryOut:
    """'요청됨', '배정됨', '배송중'에서만. 재고를 되돌린다."""
    return await service.cancel(delivery_id, body)


@router.post("/{delivery_id}/resume", summary="멈춘 로봇 재개 승인 (관리자)")
async def resume(delivery_id: Id, body: ResumeIn) -> DeliveryOut:
    """로봇에게 이어서 가라고 보낸다. 상태는 바뀌지 않는다."""
    return await service.resume(delivery_id, body)
