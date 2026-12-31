"""/api/robots 주소"""
from typing import Annotated

from fastapi import APIRouter, Query

from ..schemas.common import Mode, SessionId
from ..schemas.robot import ReleaseIn, RobotOut, StopIn, StopOut
from ..services import robot_service as service

router = APIRouter(prefix="/robots", tags=["로봇"])


@router.get("", summary="⑥ 로봇 상태")
async def list_robots() -> list[RobotOut]:
    """DB에 저장된 로봇별 현재 상태"""
    return await service.get_list()


@router.get("/logs", summary="로봇 상태 기록")
async def list_robot_logs(
    session_id: SessionId | None = None,
    mode: Mode | None = None,
    name: Annotated[str | None, Query(description="로봇 이름. 예: robot1")] = None,
    limit: Annotated[int, Query(ge=1, le=500)] = 100,
) -> list[RobotOut]:
    """상태나 비상정지가 바뀐 기록, 최근 순"""
    return await service.get_logs(session_id, mode, name, limit)


@router.post("/stop", summary="비상정지 (작업자, 관리자)")
async def stop_robots(body: StopIn) -> StopOut:
    """name을 안 보내면 모든 로봇"""
    return await service.stop(body)


@router.post("/release", summary="비상정지 해제 (작업자, 관리자)")
async def release_robots(body: ReleaseIn) -> StopOut:
    """name을 안 보내면 모든 로봇"""
    return await service.release(body)
