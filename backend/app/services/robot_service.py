"""로봇 규칙: 상태 저장, 비상정지와 해제"""
import asyncio
import logging

from ..core import ros
from ..core.database import now
from ..core.exceptions import AppError
from ..repositories import delivery_repository, robot_log_repository, robot_repository
from ..schemas.delivery import ResumeIn
from ..schemas.robot import ReleaseIn, StopIn
from . import delivery_service, mode_service

log = logging.getLogger("uvicorn.error")


async def get_list() -> list[dict]:
    """모든 로봇의 현재 상태"""
    return await robot_repository.find_all()


async def get_logs(session_id: str | None, mode: str | None, name: str | None, limit: int) -> list[dict]:
    """최근 순"""
    query = {"session_id": session_id, "mode": mode, "name": name}
    return await robot_log_repository.find_many({k: v for k, v in query.items() if v is not None}, limit)


async def update_status(name: str, state: str, emergency_stop: bool, battery: float,
                        pos_x: float, pos_y: float) -> None:
    """주소는 없다. ROS 구독(battery_state, amcl_pose, mission/state)에서 호출한다.
    turtle_status는 덮어쓰고, state나 emergency_stop이 바뀌면 turtle_status_log에도 새로 쌓는다.
    """
    doc = {**await mode_service.session_fields(), "name": name, "state": state,
           "emergency_stop": emergency_stop, "battery": battery,
           "pos_x": pos_x, "pos_y": pos_y, "updated_at": now()}
    before = await robot_repository.upsert_by_name(name, doc)
    if before is None or (before["state"], before["emergency_stop"]) != (state, emergency_stop):
        await robot_log_repository.insert(doc)
    if state == "대기":
        await delivery_service.assign_waiting()


# ---------- 비상정지 ----------
async def stop(body: StopIn) -> dict:
    """한 대가 응답하지 않아도 나머지는 멈춘다. 배송 잠금(LOCK)을 기다리지 않는다."""
    log.warning("비상정지: %s (요청: %s)", body.name or "모든 로봇", body.requested_by)
    robots, _ = await _targets(body.name)
    results = await asyncio.gather(
        *(ros.call([r["name"]], "safety/stop") for r in robots), return_exceptions=True)
    return await _save(robots, results, True)


async def release(body: ReleaseIn) -> dict:
    """배송 중이던 로봇은 mission/resume(임무 노드가 잠금을 풀고 이어서 간다), 나머지는 safety/unlock."""
    log.warning("비상정지 해제: %s (승인: %s)", body.name or "모든 로봇", body.approved_by)
    robots, deliveries = await _targets(body.name)

    async def unlock(robot: dict) -> None:
        """배송 중이던 로봇은 위에서 보낸 resume의 결과를, 나머지는 unlock의 결과를 쓴다."""
        if robot["id"] not in resumed:
            await ros.call([robot["name"]], "safety/unlock")
        elif resumed[robot["id"]]:
            raise resumed[robot["id"]]

    resumed: dict[str, Exception | None] = {}
    for d in deliveries:
        error = None
        try:
            await delivery_service.resume(d["id"], ResumeIn(approved_by=body.approved_by))
        except AppError as e:
            error = e
        resumed.update({i: error for i in (d.get("robot_id"), d.get("robot_id_2")) if i})
    results = await asyncio.gather(*(unlock(r) for r in robots), return_exceptions=True)
    done = await _save(robots, results, False)
    await delivery_service.assign_waiting()
    return done


async def _targets(name: str | None) -> tuple[list[dict], list[dict]]:
    """대상 로봇과, 그 로봇이 맡은 배송. 둘이 같이 옮기는 중이면 짝도 포함한다."""
    robots = await robot_repository.find_all()
    active = await delivery_repository.find_active()
    if name is None:
        return robots, active
    picked = {r["id"] for r in robots if r["name"] == name}
    if not picked:
        raise AppError(404, "로봇을 찾을 수 없습니다")
    mine = [d for d in active if picked & {d.get("robot_id"), d.get("robot_id_2")}]
    for d in mine:
        picked |= {d.get("robot_id"), d.get("robot_id_2")}
    return [r for r in robots if r["id"] in picked], mine


async def _save(robots: list[dict], results: list, stopped: bool) -> dict:
    """명령이 성공한 로봇만 DB에 적고, 성공과 실패를 나눠 돌려준다."""
    done, failed = [], []
    for robot, result in zip(robots, results):
        if isinstance(result, BaseException):
            log.error("%s 비상정지 %s 실패: %s", robot["name"], "요청" if stopped else "해제", result)
            failed.append(robot["name"])
            continue
        done.append(robot["name"])
        if robot["emergency_stop"] != stopped:
            after = await robot_repository.set_emergency_stop(robot["name"], stopped)
            await robot_log_repository.insert({
                **{k: v for k, v in after.items() if k != "id"},
                **await mode_service.session_fields(), "updated_at": now()})
    return {"done": done, "failed": failed, "robot_connected": ros.CONNECTED}
