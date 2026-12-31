"""/api/workers 주소"""
from fastapi import APIRouter

from ..schemas.common import Count
from ..schemas.worker import WorkerIn, WorkerOut, WorkerPatch
from ..services import worker_service as service

router = APIRouter(prefix="/workers", tags=["인부"])

# 주소의 worker_id는 _id가 아니라 인부 ID(1, 2, 3...)이다


@router.get("", summary="인부 목록")
async def list_workers() -> list[WorkerOut]:
    """모든 인부"""
    return await service.get_list()


@router.get("/{worker_id}", summary="인부 한 명")
async def get_worker(worker_id: Count) -> WorkerOut:
    """없는 인부 ID면 404"""
    return await service.get(worker_id)


@router.post("", status_code=201, summary="인부 등록")
async def create_worker(body: WorkerIn) -> WorkerOut:
    """인부 ID나 ArUco 번호가 겹치면 409"""
    return await service.create(body)


@router.patch("/{worker_id}", summary="인부 수정")
async def update_worker(worker_id: Count, body: WorkerPatch) -> WorkerOut:
    """보낸 칸만 바꾼다."""
    return await service.update(worker_id, body)
