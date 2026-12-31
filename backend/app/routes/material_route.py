"""/api/materials 주소"""
from fastapi import APIRouter

from ..schemas.common import Id
from ..schemas.material import MaterialIn, MaterialOut, MaterialPatch
from ..services import material_service as service

router = APIRouter(prefix="/materials", tags=["자재"])

# exclude_unset: DB에 없는 칸(geometry 등)은 응답에서도 뺀다


@router.get("", summary="⑦ 자재와 재고 목록", response_model_exclude_unset=True)
async def list_materials() -> list[MaterialOut]:
    """모든 자재와 남은 수량"""
    return await service.get_list()


@router.post("", status_code=201, summary="자재 등록", response_model_exclude_unset=True)
async def create_material(body: MaterialIn) -> MaterialOut:
    """property를 안 보내면 기본값(무게 0)이 들어간다."""
    return await service.create(body)


@router.patch("/{material_id}", summary="자재 수정", response_model_exclude_unset=True)
async def update_material(material_id: Id, body: MaterialPatch) -> MaterialOut:
    """보낸 칸만 바꾼다."""
    return await service.update(material_id, body)
