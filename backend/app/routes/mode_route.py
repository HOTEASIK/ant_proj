"""/api/mode 주소"""
from fastapi import APIRouter

from ..schemas.mode import ModeIn, ModeOut
from ..services import mode_service as service

router = APIRouter(prefix="/mode", tags=["모드"])


@router.get("", summary="현재 모드와 세션")
async def get_mode() -> ModeOut:
    """한 번도 정한 적이 없으면 404"""
    return await service.get_current()


@router.post("", status_code=201, summary="④ 낮/밤 전환")
async def change_mode(body: ModeIn) -> ModeOut:
    """이미 그 모드면 409"""
    return await service.change(body)
