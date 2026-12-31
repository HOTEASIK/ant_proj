"""자재 규칙"""
from ..core.exceptions import AppError
from ..repositories import material_repository
from ..schemas.material import MaterialIn, MaterialPatch
from . import mode_service


async def get_list() -> list[dict]:
    """모든 자재"""
    return await material_repository.find_all()


async def create(body: MaterialIn) -> dict:
    """property를 안 보냈으면 기본값이 이미 들어 있다. material_list에는 session_id를 넣지 않는다."""
    return await material_repository.insert(
        {**body.model_dump(exclude_unset=True), "mode": (await mode_service.session_fields())["mode"]})


async def update(material_id: str, body: MaterialPatch) -> dict:
    """보낸 칸만 바꾼다. 없는 자재면 404"""
    changes = body.model_dump(exclude_unset=True)
    if not changes:
        raise AppError(400, "수정할 값이 없습니다")
    doc = await material_repository.update(material_id, changes)
    if doc is None:
        raise AppError(404, "자재를 찾을 수 없습니다")
    return doc
