"""/api/zones 주소"""
from fastapi import APIRouter

from ..schemas.common import Id
from ..schemas.zone import ZoneIn, ZoneOut, ZonePatch
from ..services import zone_service as service

router = APIRouter(prefix="/zones", tags=["구역"])


@router.get("", summary="구역 목록")
async def list_zones() -> list[ZoneOut]:
    """모든 구역. 맵에서 지정하지 않은 옛 구역은 x1 등이 null이다."""
    return await service.get_list()


@router.post("", status_code=201, summary="구역 지정")
async def create_zone(body: ZoneIn) -> ZoneOut:
    """맵에서 찍은 두 점으로 만든다. 정차 위치는 서버가 가운데로 정한다."""
    return await service.create(body)


@router.patch("/{zone_id}", summary="구역 수정")
async def update_zone(zone_id: Id, body: ZonePatch) -> ZoneOut:
    """보낸 칸만 바꾼다. 영역은 다섯 칸을 한꺼번에 보내야 한다."""
    return await service.update(zone_id, body)


@router.delete("/{zone_id}", summary="구역 삭제")
async def delete_zone(zone_id: Id) -> ZoneOut:
    """이 구역으로 가는 배송이 남아 있으면 409"""
    return await service.delete(zone_id)
