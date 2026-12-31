"""인부와 로그인 규칙"""
import asyncio

from ..core.exceptions import AppError
from ..repositories import worker_repository
from ..schemas.worker import LoginIn, WorkerIn, WorkerPatch
from . import mode_service

LOCK = asyncio.Lock()  # marker_id는 고유 인덱스가 없어서 확인과 저장 사이에 끼어들지 못하게 한다


async def login(body: LoginIn) -> dict:
    """worker_id로 찾고 name까지 같으면 그 인부를 돌려준다."""
    worker = await worker_repository.find_by_worker_id(body.worker_id)
    if worker is None or worker["name"] != body.name:
        raise AppError(401, "이름 또는 인부 ID가 맞지 않습니다")
    return worker


async def get_list() -> list[dict]:
    """모든 인부"""
    return await worker_repository.find_all()


async def get(worker_id: int) -> dict:
    """인부 한 명. 없으면 404"""
    worker = await worker_repository.find_by_worker_id(worker_id)
    if worker is None:
        raise AppError(404, "인부를 찾을 수 없습니다")
    return worker


async def _check_marker(marker_id: str, worker_id: int) -> None:
    """다른 인부가 이미 쓰는 ArUco 번호면 409"""
    owner = await worker_repository.find_by_marker_id(marker_id)
    if owner and owner["worker_id"] != worker_id:
        raise AppError(409, "이미 다른 인부가 쓰는 ArUco 번호입니다")


async def create(body: WorkerIn) -> dict:
    """인부 등록. 겹치는 번호를 먼저 확인한다."""
    async with LOCK:
        if await worker_repository.find_by_worker_id(body.worker_id):
            raise AppError(409, "이미 등록된 인부 ID입니다")
        await _check_marker(body.marker_id, body.worker_id)
        return await worker_repository.insert({**body.model_dump(), **await mode_service.session_fields()})


async def update(worker_id: int, body: WorkerPatch) -> dict:
    """보낸 칸만 바꾼다. 없는 인부면 404"""
    changes = body.model_dump(exclude_unset=True)
    if not changes:
        raise AppError(400, "수정할 값이 없습니다")
    async with LOCK:
        if "marker_id" in changes:
            await _check_marker(changes["marker_id"], worker_id)
        worker = await worker_repository.update(worker_id, changes)
    if worker is None:
        raise AppError(404, "인부를 찾을 수 없습니다")
    return worker
