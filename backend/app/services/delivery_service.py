"""배송 규칙: 요청 확인, 재고, 로봇 배정, 상태 변경.

요청됨 → 배정됨 → 배송중 → 도착 → 완료 (중간에 실패 / 취소)
로봇이 진행 상황을 알려주면 report()가, 사람이 버튼을 누르면 나머지 함수가 상태를 바꾼다.
ROS의 mission_id로는 배송의 id를 그대로 쓴다.
"""
import logging
import math
import asyncio
from datetime import timedelta

from ..core import ros, ros_feed
from ..core.config import MAX_PAYLOAD_KG, MIN_BATTERY, ROBOT_TIMEOUT_SEC
from ..core.database import now
from ..core.exceptions import AppError
from ..repositories import (delivery_repository, material_repository, robot_repository,
                            worker_repository, zone_repository)
from ..schemas.delivery import (CancelIn, DeliveryIn, LoadIn, ResumeIn, UnloadIn, WorkerActionIn,
                                ZoneConfirmIn)
from . import mode_service

log = logging.getLogger("uvicorn.error")

# 한 로봇에 배송 두 개가 배정되거나 취소와 배정이 겹치는 일을 막는다. 서버는 프로세스 1개로 켜야 한다.
LOCK = asyncio.Lock()

ACTIVE = ["배정됨", "배송중", "도착"]  # 로봇이 붙잡혀 있는 상태
REPORT_FROM = {"배송중": ["배정됨"], "도착": ["배송중"], "실패": ACTIVE}  # 바꿀 상태: 직전 상태


# ---------- 조회 ----------
async def get_list(session_id: str | None, mode: str | None, status: str | None,
             marker_id: str | None, limit: int) -> list[dict]:
    """값이 있는 조건만 골라 찾는다."""
    query = {"session_id": session_id, "mode": mode, "status": status, "marker_id": marker_id}
    return await delivery_repository.find_many({k: v for k, v in query.items() if v is not None}, limit)


async def get(delivery_id: str) -> dict:
    """배송 한 건. 없으면 404"""
    delivery = await delivery_repository.find_by_id(delivery_id)
    if delivery is None:
        raise AppError(404, "배송을 찾을 수 없습니다")
    return delivery


# ---------- 요청과 배정 ----------
async def create(body: DeliveryIn) -> dict:
    """확인 → 재고 빼기 → '요청됨'으로 저장 → 배정 시도. 하나라도 맞지 않으면 재고를 빼기 전에 거절한다."""
    session = await mode_service.session_fields()
    material = await material_repository.find_by_id(body.material_id)
    if material is None:
        raise AppError(400, "없는 자재입니다")
    await _check_zone(body.dest_zone)
    if body.marker_id is None and session["mode"] == "낮":
        raise AppError(400, "낮에는 요청한 인부의 marker_id가 필요합니다")
    if body.marker_id is not None and await worker_repository.find_by_marker_id(body.marker_id) is None:
        raise AppError(400, "등록되지 않은 marker_id입니다")

    robot_count = material["robot_count"]
    if robot_count is None:
        raise AppError(400, "로봇 몇 대로 옮길지 정하지 않은 자재입니다. robot_count를 먼저 입력하세요")
    mass = material.get("property", {}).get("mass_kg", 0)
    if mass == 0:
        raise AppError(400, "무게를 입력하지 않은 자재입니다. property를 먼저 입력하세요")
    weight, limit = round(mass * body.quantity, 6), MAX_PAYLOAD_KG * robot_count
    if weight > limit:
        raise AppError(400, f"너무 무겁습니다. {weight:g}kg인데 {limit:g}kg까지 옮길 수 있습니다")

    if not await material_repository.change_stock(body.material_id, -body.quantity):
        raise AppError(409, "남은 수량이 부족합니다")
    try:
        delivery = await delivery_repository.insert({
            **session, **body.model_dump(), "robot_id": None, "robot_id_2": None,
            "status": "요청됨", "requested_at": now(), "eta_at": None, "departed_at": None,
            "arrived_at": None, "completed_at": None, "fail_reason": None})
    except Exception:
        await material_repository.change_stock(body.material_id, body.quantity)
        raise
    await assign_waiting()
    return await get(delivery["id"])


async def assign_waiting() -> None:
    """먼저 요청된 순서대로 쉬는 로봇을 배정한다. 로봇이 모자라면 '요청됨'으로 기다린다."""
    async with LOCK:
        while delivery := await delivery_repository.find_waiting():
            material = await material_repository.find_by_id(delivery["material_id"])
            zone = await zone_repository.find_by_id(delivery["dest_zone"])
            if not (material and zone and material["robot_count"]):
                await _end(delivery, "실패", fail_reason="자재나 구역 정보가 없어짐")
                continue
            robots = await _pick_robots(material)
            if robots is None:
                return
            try:
                await _send_call(delivery, material, zone, [r["name"] for r in robots])
            except AppError as e:
                log.warning("배송 %s 배정 실패, 다음에 다시 시도: %s", delivery["id"], e.detail)
                return
            await delivery_repository.update(delivery["id"], {
                "status": "배정됨", "robot_id": robots[0]["id"],
                "robot_id_2": robots[1]["id"] if len(robots) == 2 else None})


async def _pick_robots(material: dict) -> list[dict] | None:
    """싣는 곳에서 가까운 순으로 필요한 만큼. 모자라면 None."""
    busy = [i for d in await delivery_repository.find_active() for i in _robot_ids(d)]
    ready = await robot_repository.find_ready(
        MIN_BATTERY, now() - timedelta(seconds=ROBOT_TIMEOUT_SEC), busy)
    pickup = (material["pickup_x"], material["pickup_y"])
    def distance(robot):
        """싣는 곳까지의 직선거리 (m)"""
        at = ros_feed.poses.get(robot["name"], robot)  # 실시간 위치가 없으면 DB의 마지막 위치
        return math.dist((at["pos_x"], at["pos_y"]), pickup)
    ready.sort(key=distance)
    need = material["robot_count"]
    return ready[:need] if len(ready) >= need else None


async def _send_call(delivery: dict, material: dict, zone: dict, robots: list[str]) -> None:
    """로봇에게 배송을 맡긴다. 1대면 mission/call, 2대면 carry/request"""
    items = [{"item_id": material["id"], "quantity": delivery["quantity"]}]
    if len(robots) == 1:
        await ros.call(robots, "mission/call", request_id=delivery["id"],
                       worker_id=await _requester(delivery["marker_id"]), items=items,
                       zone_id=zone["id"], requested_at=delivery["requested_at"])
    else:
        await ros.call(robots, "carry/request", request_id=delivery["id"], items=items,
                       pickup=[material[f"pickup_{k}"] for k in ("x", "y", "yaw")],
                       dest=[zone[f"stop_{k}"] for k in ("x", "y", "yaw")])


# ---------- 사람이 누르는 버튼 ----------
async def confirm_load(delivery_id: str, body: LoadIn) -> dict:
    """실제로 실은 수량이 요청보다 적으면 수량을 고치고 나머지는 재고로 돌린다."""
    async with LOCK:
        delivery = await _get_in(delivery_id, ["배정됨"])
        short = delivery["quantity"] - body.quantity
        if short < 0:
            raise AppError(400, f"요청한 수량({delivery['quantity']}개)보다 많이 실었습니다")
        if short > 0 and not body.allow_short:
            raise AppError(409, f"{short}개 모자랍니다. 그대로 출발하려면 allow_short를 true로 보내세요")
        await _command(delivery, "confirm_load", operator_id=body.operator, allow_short=body.allow_short,
                 items=[{"item_id": delivery["material_id"], "quantity": body.quantity}])
        if short > 0:
            delivery = await delivery_repository.update(delivery_id, {"quantity": body.quantity})
            await material_repository.change_stock(delivery["material_id"], short)
        return delivery


async def confirm_zone(delivery_id: str, body: ZoneConfirmIn) -> dict:
    """인부가 다른 구역으로 옮겼으면 목적지도 바꾼다."""
    await _check_zone(body.zone_id)
    async with LOCK:
        delivery = await _get_in(delivery_id, ["배정됨", "배송중"])
        _check_owner(delivery, body.marker_id)
        await _command(delivery, "confirm_zone", requester_id=await _requester(body.marker_id),
                 zone_id=body.zone_id)
        return await delivery_repository.update(delivery_id, {"dest_zone": body.zone_id})


async def complete(delivery_id: str, body: WorkerActionIn) -> dict:
    """수령 확인. '도착' → '완료'"""
    async with LOCK:
        delivery = await _get_in(delivery_id, ["도착"])
        _check_owner(delivery, body.marker_id)
        # 2대로 옮길 때는 수령 확인이 따로 없고 '내렸습니다'(confirm_unload)를 쓴다
        two = bool(delivery["robot_id_2"])
        who = {"operator_id" if two else "requester_id": await _requester(body.marker_id)}
        await _command(delivery, "confirm_unload" if two else "confirm_receipt", **who)
        return await _end(delivery, "완료", completed_at=now())


async def hold_departure(delivery_id: str, body: WorkerActionIn) -> dict:
    """수령 확인을 누른 직후(5초 안)에도 누를 수 있어서 '완료'도 받는다. 상태는 그대로다."""
    async with LOCK:
        delivery = await _get_in(delivery_id, ["도착", "완료"])
        _check_owner(delivery, body.marker_id)
        await _command(delivery, "hold_departure", requester_id=await _requester(body.marker_id))
        return delivery


async def confirm_unload(delivery_id: str, body: UnloadIn) -> dict:
    """도착한 배송이면 완료로 바꾼다 (밤 보충처럼 받을 인부가 없을 때).
    실패나 취소로 되돌아온 짐을 내린 것이면 상태는 그대로다.
    """
    async with LOCK:
        delivery = await _get_in(delivery_id, ["도착", "실패", "취소"])
        await _command(delivery, "confirm_unload", operator_id=body.operator)
        if delivery["status"] != "도착":
            return delivery
        return await _end(delivery, "완료", completed_at=now())


async def cancel(delivery_id: str, body: CancelIn) -> dict:
    """배송 취소. 로봇이 배정됐으면 로봇에게도 알린다."""
    async with LOCK:
        delivery = await _get_in(delivery_id, ["요청됨", "배정됨", "배송중"])
        if _robot_ids(delivery):
            await _command(delivery, "cancel", requester_id=await _requester(body.requested_by))
        return await _end(delivery, "취소")


async def resume(delivery_id: str, body: ResumeIn) -> dict:
    """멈춘 로봇에게 이어서 가라고 보낸다. 비상정지 해제(robot_service.release)도 이 함수를 쓴다."""
    async with LOCK:
        delivery = await get(delivery_id)
        await _command(delivery, "resume", approved_by=body.approved_by)
        return delivery


# ---------- 로봇이 알려주는 진행 상황 ----------
async def report(delivery_id: str, status: str, eta_sec: float | None = None,
           fail_reason: str | None = None) -> dict:
    """주소는 없다. ROS mission/state 구독에서 호출한다. status는 배송중 / 도착 / 실패."""
    async with LOCK:
        delivery = await get(delivery_id)
        if delivery["status"] != status and delivery["status"] not in REPORT_FROM[status]:
            raise AppError(409, f"'{delivery['status']}' 상태에서 '{status}'(으)로 바꿀 수 없습니다")
        changed = delivery["status"] != status
        if status == "실패":
            return await _end(delivery, "실패", fail_reason=fail_reason or "이유 없음") if changed else delivery
        changes = {"status": status}
        if changed:
            changes["departed_at" if status == "배송중" else "arrived_at"] = now()
        if status == "배송중" and eta_sec is not None and eta_sec >= 0:  # 모르면 -1이 온다
            changes["eta_at"] = now() + timedelta(seconds=eta_sec)
        return await delivery_repository.update(delivery_id, changes)


# ---------- 내부 함수 ----------
async def _check_zone(zone_id: str) -> None:
    """배송할 수 있는 구역인지. 맵에서 지정하지 않은 옛 구역은 거절한다."""
    zone = await zone_repository.find_by_id(zone_id)
    if zone is None:
        raise AppError(400, "없는 구역입니다")
    if "x1" not in zone:
        raise AppError(400, "맵에서 위치를 지정하지 않은 구역입니다")


def _robot_ids(delivery: dict) -> list[str]:
    """배정된 로봇의 id. 0개, 1개 또는 2개"""
    return [i for i in (delivery.get("robot_id"), delivery.get("robot_id_2")) if i]


async def _get_in(delivery_id: str, allowed: list[str]) -> dict:
    """배송을 가져온다. 상태가 allowed에 없으면 409"""
    delivery = await get(delivery_id)
    if delivery["status"] not in allowed:
        raise AppError(409, f"지금 '{delivery['status']}' 상태라서 할 수 없습니다. "
                            f"가능한 상태: {', '.join(allowed)}")
    return delivery


def _check_owner(delivery: dict, marker_id: str) -> None:
    """요청한 인부가 아니면 403"""
    if delivery.get("marker_id") != marker_id:
        raise AppError(403, "이 배송을 요청한 인부가 아닙니다")


async def _requester(who: str | None) -> str:
    """marker_id면 ROS가 쓰는 worker_id로 바꾼다. 관리자 이름이면 그대로."""
    worker = await worker_repository.find_by_marker_id(who) if who else None
    return str(worker["worker_id"]) if worker else who or ""


async def _command(delivery: dict, action: str, **request) -> None:
    """배정된 로봇에 명령을 보낸다. 거절되거나 실패하면 예외가 나서 DB는 바뀌지 않는다."""
    ids = _robot_ids(delivery)
    if not ids:
        raise AppError(409, "아직 로봇이 배정되지 않은 배송입니다")
    prefix = "carry" if len(ids) == 2 and action in ("confirm_load", "confirm_unload") else "mission"
    robots = [r["name"] for r in await robot_repository.find_by_ids(ids)]
    await ros.call(robots, f"{prefix}/{action}", mission_id=delivery["id"], **request)


async def _end(delivery: dict, status: str, **changes) -> dict:
    """배송을 끝낸다. 실패와 취소는 재고를 되돌린다."""
    ended = await delivery_repository.update(delivery["id"], {"status": status, **changes})
    if status in ("실패", "취소"):
        await material_repository.change_stock(delivery["material_id"], delivery["quantity"])
    return ended
