"""/api/login 주소"""
from fastapi import APIRouter

from ..schemas.worker import LoginIn, WorkerOut
from ..services import worker_service as service

router = APIRouter(prefix="/login", tags=["로그인"])


@router.post("", summary="이름과 인부 ID로 로그인")
async def login(body: LoginIn) -> WorkerOut:
    """맞으면 그 인부의 정보를, 틀리면 401을 돌려준다."""
    return await service.login(body)
