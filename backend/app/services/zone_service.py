"""구역 규칙: 두 점으로 만든 직사각형과 정차 위치"""
import math

from ..core.exceptions import AppError
from ..repositories import delivery_repository, zone_repository
from ..schemas.zone import ZoneIn, ZonePatch
from . import map_service, mode_service

MIN_SIDE = 0.3  # 구역의 한 변은 이보다 길어야 한다 (m)


async def get_list() -> list[dict]:
    """모든 구역"""
    return await zone_repository.find_all()


async def create(body: ZoneIn) -> dict:
    """구역을 만든다. 정차 위치는 직사각형의 가운데로 정한다."""
    session = await mode_service.session_fields()
    area = body.model_dump()
    await _check_name(body.name)
    return await zone_repository.insert({**area, **await _stop_in_middle(area), **session})


async def update(zone_id: str, body: ZonePatch) -> dict:
    """보낸 칸만 바꾼다. 영역이 바뀌면 정차 위치도 다시 정한다."""
    changes = body.model_dump(exclude_unset=True)
    if not changes:
        raise AppError(400, "수정할 값이 없습니다")
    before = await _get(zone_id)
    if "x1" in changes:
        changes = {**await _stop_in_middle(changes), **changes}
    elif "x1" not in before:
        raise AppError(400, "맵에서 위치를 지정하지 않은 구역입니다. 영역도 같이 보내세요")
    if "name" in changes:
        await _check_name(changes["name"], zone_id)
    doc = await zone_repository.update(zone_id, changes)
    if doc is None:
        raise AppError(404, "구역을 찾을 수 없습니다")
    return doc


async def delete(zone_id: str) -> dict:
    """구역을 지우고, 지운 구역을 돌려준다."""
    zone = await _get(zone_id)
    if await delivery_repository.is_zone_in_use(zone_id):
        raise AppError(409, "이 구역으로 가는 배송이 있습니다. 배송이 끝나거나 취소된 뒤에 삭제하세요")
    await zone_repository.delete(zone_id)
    return zone


async def _get(zone_id: str) -> dict:
    """구역 하나. 없으면 404"""
    zone = await zone_repository.find_by_id(zone_id)
    if zone is None:
        raise AppError(404, "구역을 찾을 수 없습니다")
    return zone


async def _check_name(name: str, zone_id: str | None = None) -> None:
    """다른 구역이 이미 쓰는 이름이면 409"""
    same = await zone_repository.find_by_name(name)
    if same and same["id"] != zone_id:
        raise AppError(409, "같은 이름의 구역이 이미 있습니다")


async def _stop_in_middle(area: dict) -> dict:
    """로봇은 직사각형의 가운데에 선다."""
    dx, dy, yaw = area["x2"] - area["x1"], area["y2"] - area["y1"], area["area_yaw"]
    width = abs(dx * math.cos(yaw) + dy * math.sin(yaw))
    height = abs(dy * math.cos(yaw) - dx * math.sin(yaw))
    if min(width, height) < MIN_SIDE:
        raise AppError(400, f"구역이 너무 작습니다. 가로와 세로가 {MIN_SIDE}m 이상이어야 합니다")
    x, y = area["x1"] + dx / 2, area["y1"] + dy / 2
    if not await map_service.can_stand(x, y):
        raise AppError(400, "구역의 가운데가 벽이거나 벽에 너무 가까워 로봇이 설 수 없습니다. 다시 지정하세요")
    return {"stop_x": x, "stop_y": y, "stop_yaw": yaw}
