from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta

import pytest

from conftest import run

from app.core import ros
from app.core.config import KST
from app.core.exceptions import AppError
from app.services import delivery_service, mode_service, robot_service

NOID = "a" * 24
P = {"mass_kg": 1, "material": "면", "solid": False}


def ok(r, status=200):
    assert r.status_code == status, r.text
    return r.json()


@pytest.fixture
def site(api):
    ok(api.post("/api/mode", json={"mode": "낮", "changed_by": "관리자"}), 201)
    m = {"total_qty": 10, "available_qty": 10, "robot_count": 1, "pickup_x": 0, "pickup_y": 0, "pickup_yaw": 0}
    add = lambda **k: ok(api.post("/api/materials", json={**m, **k}), 201)["id"]
    zone = lambda n: ok(api.post("/api/zones", json={"name": n, "x1": 4, "y1": 0, "x2": 6, "y2": 2}), 201)["id"]
    ok(api.post("/api/workers", json={"worker_id": 1, "name": "김철수", "marker_id": "3"}), 201)
    ok(api.post("/api/workers", json={"worker_id": 2, "name": "이영희", "marker_id": "5"}), 201)
    return {"glove": add(name="장갑", property=P), "pipe": add(name="파이프", robot_count=2, property={**P, "mass_kg": 4}),
            "unknown": add(name="탁자", robot_count=None, property=P), "noweight": add(name="상자"),
            "a": zone("A구역"), "b": zone("B구역")}


def robot(name, state="대기", stop=False, battery=80, x=0.0):
    run(robot_service.update_status, name, state, stop, battery, x, 0)


def order(api, site, item="glove", qty=1, marker="3", status=201):
    return ok(api.post("/api/deliveries", json={"material_id": site[item], "quantity": qty,
                                                "dest_zone": site["a"], "marker_id": marker}), status)


def stock(api, site, item="glove"):
    return next(m for m in api.get("/api/materials").json() if m["id"] == site[item])["available_qty"]


def press(api, d, action, body, status=200):
    return ok(api.post(f"/api/deliveries/{d['id']}/{action}", json=body), status)


def test_no_session(api):
    ok(api.get("/api/mode"), 404)
    ok(api.post("/api/zones", json={"name": "A", "x1": 0, "y1": 0, "x2": 1, "y2": 1}), 409)
    assert api.get("/api/analytics").json()["aruco_rate"] is None
    for p in ("materials", "zones", "workers", "robots", "robots/logs", "deliveries"):
        assert ok(api.get(f"/api/{p}")) == []


def test_mode_sessions(api, monkeypatch):
    def at(*a): monkeypatch.setattr(mode_service, "now", lambda: datetime(*a, tzinfo=KST))
    def change(mode, status=201): return ok(api.post("/api/mode", json={"mode": mode, "changed_by": "x"}), status)
    at(2026, 12, 29, 3); assert change("밤")["session_id"] == "2026-12-28"
    at(2026, 12, 29, 9); assert change("낮")["session_id"] == "2026-12-29"
    change("낮", 409)
    at(2026, 12, 30, 1); assert change("밤")["session_id"] == "2026-12-29"
    change("밤", 409)
    at(2026, 12, 30, 9); assert change("낮")["session_id"] == "2026-12-30"
    assert api.get("/api/mode").json()["session_id"] == "2026-12-30"


def test_materials(api, site, mongo):
    rows = {m["name"]: m for m in api.get("/api/materials").json()}
    assert rows["상자"]["property"] == {"mass_kg": 0, "material": "없음", "solid": False}
    assert "session_id" not in mongo.material_list.find_one()
    url = f"/api/materials/{site['pipe']}"
    assert ok(api.patch(url, json={"available_qty": 5}))["property"]["mass_kg"] == 4
    ok(api.patch(url, json={"available_qty": 11}), 422)
    ok(api.patch(url, json={}), 400)
    ok(api.patch(f"/api/materials/{NOID}", json={"name": "x"}), 404)


def test_zones_workers_login(api, site):
    assert ok(api.patch(f"/api/zones/{site['a']}", json={"stop_x": 9}))["stop_x"] == 9
    ok(api.patch(f"/api/zones/{NOID}", json={"stop_x": 9}), 404)
    new = {"worker_id": 3, "name": "박", "marker_id": "9"}
    ok(api.post("/api/workers", json={**new, "worker_id": 1}), 409)
    ok(api.post("/api/workers", json={**new, "marker_id": "3"}), 409)
    ok(api.patch("/api/workers/2", json={"marker_id": "3"}), 409)
    assert ok(api.patch("/api/workers/2", json={"marker_id": "5", "name": "이"}))["name"] == "이"
    ok(api.patch("/api/workers/99", json={"name": "x"}), 404)
    ok(api.get("/api/workers/99"), 404)
    ok(api.get("/api/workers/99999999999999999999"), 422)
    assert ok(api.post("/api/login", json={"worker_id": 1, "name": " 김철수 "}))["marker_id"] == "3"
    ok(api.post("/api/login", json={"worker_id": 1, "name": "이영희"}), 401)
    ok(api.post("/api/login", json={"worker_id": 99, "name": "김철수"}), 401)


def test_worker_role(api, mongo, site):
    login = lambda: ok(api.post("/api/login", json={"worker_id": 1, "name": "김철수"}))["role"]
    assert login() == "작업자"
    mongo.worker_list.update_one({"worker_id": 1}, {"$unset": {"role": ""}})  # 역할 칸이 생기기 전에 등록한 인부
    assert login() == "작업자"
    ok(api.patch("/api/workers/1", json={"role": "관리자"}))
    assert login() == "관리자"
    ok(api.patch("/api/workers/1", json={"role": "사장"}), 422)
    new = {"worker_id": 9, "name": "박관리", "marker_id": "9", "role": "관리자"}
    assert ok(api.post("/api/workers", json=new), 201)["role"] == "관리자"


def test_maps(api, site, monkeypatch):
    form = {"name": "1층", "resolution": 0.05, "origin_x": 0, "origin_y": 0, "origin_yaw": 0}
    up = lambda data, s: ok(api.post("/api/maps", data=form, files={"pgm_file": ("m.pgm", data)}), s)
    ok(api.get("/api/maps/latest"), 404)
    pgm = b"P5\n2 2\n255\n" + bytes([0, 255, 13, 10])
    made = up(pgm, 201)
    assert ok(api.get("/api/maps/latest")) == made
    assert api.get(f"/api/maps/{made['id']}/file").content == pgm
    ok(api.get(f"/api/maps/{NOID}/file"), 404)
    up(b"hello", 400)
    up(b"P5" + bytes(15 * 1024 * 1024), 413)
    up(b"P5" + bytes(15 * 1024 * 1024 - 2), 201)


def test_order_rejected(api, site):
    base = {"material_id": site["glove"], "quantity": 1, "dest_zone": site["a"], "marker_id": "3"}
    for bad in ({"material_id": NOID}, {"dest_zone": NOID}, {"marker_id": "77"}, {"marker_id": None},
                {"material_id": site["unknown"]}, {"material_id": site["noweight"]}, {"quantity": 6}):
        ok(api.post("/api/deliveries", json={**base, **bad}), 400)
    ok(api.patch(f"/api/materials/{site['glove']}", json={"available_qty": 2}))
    order(api, site, qty=3, status=409)
    assert stock(api, site) == 2 and api.get("/api/deliveries").json() == []


def test_day_delivery(api, site, sent):
    d = order(api, site, qty=3)
    assert d["status"] == "요청됨" and stock(api, site) == 7 and sent == []
    robot("robot1", x=9); robot("robot2", "충전중")
    d = ok(api.get(f"/api/deliveries/{d['id']}"))
    assert d["status"] == "배정됨" and sent[0][:2] == (["robot1"], "mission/call")
    assert sent[0][2]["worker_id"] == "1"
    press(api, d, "complete", {"marker_id": "3"}, 409)
    press(api, d, "load", {"operator": "담당", "quantity": 4}, 400)
    press(api, d, "load", {"operator": "담당", "quantity": 2}, 409)
    assert press(api, d, "load", {"operator": "담당", "quantity": 2, "allow_short": True})["quantity"] == 2
    assert stock(api, site) == 8
    press(api, d, "zone", {"marker_id": "5", "zone_id": site["b"]}, 403)
    press(api, d, "zone", {"marker_id": "3", "zone_id": NOID}, 400)
    assert press(api, d, "zone", {"marker_id": "3", "zone_id": site["b"]})["dest_zone"] == site["b"]
    r = run(delivery_service.report, d["id"], "배송중", eta_sec=60)
    assert r["departed_at"] and (r["eta_at"] - r["departed_at"]).total_seconds() == pytest.approx(60, abs=1)
    first = r["departed_at"]
    assert run(delivery_service.report, d["id"], "배송중", eta_sec=-1)["departed_at"] == first
    press(api, d, "resume", {"approved_by": "관리자"})
    run(delivery_service.report, d["id"], "도착")
    press(api, d, "cancel", {"requested_by": "3"}, 409)
    press(api, d, "complete", {"marker_id": "5"}, 403)
    done = press(api, d, "complete", {"marker_id": "3"})
    assert done["status"] == "완료" and done["completed_at"]
    press(api, d, "hold", {"marker_id": "3"})
    press(api, d, "complete", {"marker_id": "3"}, 409)
    assert stock(api, site) == 8
    assert [s for _, s, _ in sent] == ["mission/" + x for x in (
        "call", "confirm_load", "confirm_zone", "resume", "confirm_receipt", "hold_departure")]
    assert api.get("/api/analytics").json()["trip_count"] == 1


def test_two_robots(api, site, sent):
    d = order(api, site, "pipe", 2)
    robot("robot1")
    assert api.get(f"/api/deliveries/{d['id']}").json()["status"] == "요청됨"
    robot("robot2")
    d = api.get(f"/api/deliveries/{d['id']}").json()
    assert d["status"] == "배정됨" and d["robot_id"] and d["robot_id_2"] and d["robot_id"] != d["robot_id_2"]
    press(api, d, "load", {"operator": "a", "quantity": 2})
    run(delivery_service.report, d["id"], "배송중"); run(delivery_service.report, d["id"], "도착")
    press(api, d, "complete", {"marker_id": "3"})
    assert [s for _, s, _ in sent] == ["carry/request", "carry/confirm_load", "carry/confirm_unload"]


def test_night_refill_unload(api, site, sent):
    ok(api.post("/api/mode", json={"mode": "밤", "changed_by": "관리자"}), 201)
    d = order(api, site, marker=None)
    assert d["mode"] == "밤"
    robot("robot1")
    run(delivery_service.report, d["id"], "배송중"); run(delivery_service.report, d["id"], "도착")
    assert press(api, d, "unload", {"operator": "a"})["status"] == "완료"


def test_cancel_and_fail(api, site, sent):
    d = order(api, site, qty=2)
    press(api, d, "load", {"operator": "a", "quantity": 2}, 409)
    press(api, d, "resume", {"approved_by": "a"}, 409)
    assert press(api, d, "cancel", {"requested_by": "3"})["status"] == "취소"
    assert stock(api, site) == 10 and sent == []
    press(api, d, "cancel", {"requested_by": "3"}, 409)
    d = order(api, site, qty=2)
    robot("robot1")
    failed = run(delivery_service.report, d["id"], "실패", fail_reason="NO_MARKER")
    run(delivery_service.report, d["id"], "실패")
    assert failed["fail_reason"] == "NO_MARKER" and stock(api, site) == 10
    assert press(api, d, "unload", {"operator": "a"})["status"] == "실패"
    with pytest.raises(AppError):
        run(delivery_service.report, d["id"], "도착")


def test_robot_refuses(api, site, monkeypatch):
    d = order(api, site)
    async def refuse(*a, **k): raise AppError(409, "WRONG_PHASE")
    monkeypatch.setattr(ros, "call", refuse)
    robot("robot1")
    assert api.get(f"/api/deliveries/{d['id']}").json()["status"] == "요청됨"
    monkeypatch.undo()
    robot("robot1")
    monkeypatch.setattr(ros, "call", refuse)
    assert press(api, d, "cancel", {"requested_by": "x"}, 409)["detail"] == "WRONG_PHASE"
    assert api.get(f"/api/deliveries/{d['id']}").json()["status"] == "배정됨" and stock(api, site) == 9


def test_robot_not_ready(api, site, sent, mongo):
    robot("r1", stop=True); robot("r2", battery=10); robot("r3")
    mongo.turtle_status.update_one({"name": "r3"}, {"$set": {"updated_at": datetime.now(KST) - timedelta(minutes=1)}})
    assert order(api, site)["status"] == "요청됨"


def test_robot_log(api, site):
    for a in (("대기",), ("대기",), ("배송중",), ("배송중", True)):
        robot("robot1", *a)
    logs = api.get("/api/robots/logs?name=robot1").json()
    assert [(x["state"], x["emergency_stop"]) for x in logs] == [("배송중", True), ("배송중", False), ("대기", False)]
    assert len(api.get("/api/robots").json()) == 1 and api.get("/api/robots/logs?name=no").json() == []


def test_same_time_orders(api, site, sent):
    """동시에 20건: 재고 10개만 나가고, 한 로봇에 한 건만 배정된다."""
    robot("robot1"); robot("robot2")
    body = {"material_id": site["glove"], "quantity": 1, "dest_zone": site["a"], "marker_id": "3"}
    with ThreadPoolExecutor(20) as pool:
        codes = list(pool.map(lambda _: api.post("/api/deliveries", json=body).status_code, range(20)))
    assert sorted(codes) == [201] * 10 + [409] * 10 and stock(api, site) == 0
    active = api.get("/api/deliveries?status=배정됨").json()
    assert len(active) == 2 and len({d["robot_id"] for d in active}) == 2


def test_analytics_and_filters(api, site, mongo, sent):
    d = order(api, site)
    robot("robot1")
    r = mongo.turtle_status.find_one()["_id"]
    from bson import ObjectId
    base = {"session_id": d["session_id"], "mode": "낮", "delivery_id": ObjectId(d["id"]), "robot_id": r,
            "marker_id": "3", "tried_at": datetime.now(KST)}
    mongo.aruco_log.insert_many([{**base, "success": s} for s in (True, True, False)])
    t = datetime.now(KST)
    mongo.delivery_log.update_one({}, {"$set": {"departed_at": t, "arrived_at": t + timedelta(seconds=90)}})
    assert api.get("/api/analytics").json() == {"aruco_total": 3, "aruco_success": 2, "aruco_rate": 66.7,
                                                "trip_count": 1, "avg_trip_sec": 90.0}
    assert api.get("/api/analytics?mode=밤").json()["trip_count"] == 0
    assert len(api.get("/api/deliveries?marker_id=3&status=배정됨").json()) == 1
    assert api.get("/api/deliveries?marker_id=5").json() == []


def test_websocket(api, site, sent):
    order(api, site); robot("robot1")
    with api.websocket_connect("/ws/state?marker_id=3") as ws:
        assert ws.receive_json()["deliveries"][0]["status"] == "배정됨"
        ws.receive_json()
    with api.websocket_connect("/ws/state?marker_id=99") as ws:
        assert "detail" in ws.receive_json()
    with api.websocket_connect("/ws/cctv") as ws:
        assert ws.receive_json()["robots"][0]["name"] == "robot1"
    with api.websocket_connect("/ws/admin") as ws:
        data = ws.receive_json()
        assert len(data["materials"]) == 4 and data["mode"]["mode"] == "낮"


def test_waiting_does_not_block(api, site, monkeypatch):
    """로봇의 답을 1초 기다리는 동안에도 다른 요청은 바로 처리된다."""
    import asyncio
    import time

    async def slow(*a, **k): await asyncio.sleep(1)
    monkeypatch.setattr(ros, "call", slow)
    robot("robot1")
    with ThreadPoolExecutor(1) as pool:
        waiting = pool.submit(order, api, site)
        time.sleep(0.2)
        start = time.monotonic()
        ok(api.get("/api/materials"))
        assert time.monotonic() - start < 0.5 and not waiting.done()
        assert waiting.result()["status"] == "배정됨"


def test_emergency_stop(api, site, sent, monkeypatch):
    robot("robot1"); robot("robot2")
    before = {r["name"]: r["updated_at"] for r in api.get("/api/robots").json()}
    r = ok(api.post("/api/robots/stop", json={"requested_by": "3"}))
    assert r == {"done": ["robot1", "robot2"], "failed": [], "robot_connected": False}
    assert [s[1] for s in sent] == ["safety/stop"] * 2
    robots = api.get("/api/robots").json()
    assert all(x["emergency_stop"] for x in robots) and before == {x["name"]: x["updated_at"] for x in robots}
    assert len(api.get("/api/robots/logs").json()) == 4
    d = order(api, site)
    assert d["status"] == "요청됨"  # 멈춘 로봇에는 배정하지 않는다
    ok(api.post("/api/robots/release", json={"approved_by": "관리자", "name": "robot2"}))
    d = api.get(f"/api/deliveries/{d['id']}").json()
    assert d["status"] == "배정됨" and sent[-1][:2] == (["robot2"], "mission/call")
    ok(api.post("/api/robots/stop", json={"requested_by": "3", "name": "없음"}), 404)
    # 배송 중인 로봇은 resume으로 푼다
    ok(api.post("/api/robots/stop", json={"requested_by": "3", "name": "robot2"}))
    sent.clear()
    ok(api.post("/api/robots/release", json={"approved_by": "관리자", "name": "robot2"}))
    assert [s[1] for s in sent] == ["mission/resume"]


def test_emergency_stop_pair_and_failure(api, site, sent, monkeypatch):
    robot("robot1"); robot("robot2")
    order(api, site, "pipe", 1)
    assert ok(api.post("/api/robots/stop", json={"requested_by": "3", "name": "robot1"}))["done"] == ["robot1", "robot2"]
    ok(api.post("/api/robots/release", json={"approved_by": "관리자", "name": "robot2"}))
    assert not any(x["emergency_stop"] for x in api.get("/api/robots").json())

    async def broken(robots, service, **kw):
        if robots[0] == "robot1":
            raise AppError(502, "응답 없음")
    monkeypatch.setattr(ros, "call", broken)
    r = ok(api.post("/api/robots/stop", json={"requested_by": "3"}))
    assert r["done"] == ["robot2"] and r["failed"] == ["robot1"]
    assert [x["emergency_stop"] for x in api.get("/api/robots").json()] == [False, True]


def test_pages(api):
    for path, title in {"/": "로그인", "/worker": "작업자 화면", "/admin": "관리자 화면"}.items():
        r = api.get(path)
        assert r.status_code == 200 and title in r.text and 'data-robot-connected="false"' in r.text
    for name in ("style.css", "common.js", "login.js", "worker.js", "admin.js"):
        assert api.get(f"/static/{name}").status_code == 200


def test_map_shape(api, site):
    """3도 기울고 벽이 울퉁불퉁한 가로 8m, 세로 4m 방이 반듯한 네모로 나온다."""
    import math
    import random
    random.seed(1)
    w, h, res, tilt = 240, 160, 0.05, math.radians(3)
    rows = []
    for r in range(h):
        for c in range(w):
            x, y = (c + .5) * res - 6, (h - r - .5) * res - 4  # 방 가운데가 (0, 0)
            u, v = x * math.cos(tilt) + y * math.sin(tilt), y * math.cos(tilt) - x * math.sin(tilt)
            near = max(abs(u) - 4, abs(v) - 2) + random.uniform(-.03, .03)
            rows.append(254 if near < 0 else 0 if near < .1 else 205)
    form = {"name": "방", "resolution": res, "origin_x": -6, "origin_y": -4, "origin_yaw": 0}
    pgm = b"P5\n%d %d\n255\n" % (w, h) + bytes(rows)
    made = ok(api.post("/api/maps", data=form, files={"pgm_file": ("m.pgm", pgm)}), 201)
    shape = ok(api.get(f"/api/maps/{made['id']}/shape"))
    assert math.degrees(shape["angle"]) == pytest.approx(3, abs=.3)
    room = shape["rings"][0]
    assert len(shape["rings"]) == 1 and len(room) == 4
    assert sorted(abs(x) for x, _ in room) == pytest.approx([4] * 4, abs=.1)
    assert sorted(abs(y) for _, y in room) == pytest.approx([2] * 4, abs=.1)
    blank = b"P5\n9 9\n255\n" + bytes([205] * 81)
    made = ok(api.post("/api/maps", data=form, files={"pgm_file": ("m.pgm", blank)}), 201)
    assert ok(api.get(f"/api/maps/{made['id']}/shape")) == {"angle": 0, "rings": []}
    ok(api.get(f"/api/maps/{NOID}/shape"), 404)


def test_zone_area(api, site, mongo, sent):
    """두 점으로 지정한 직사각형. 정차 위치는 가운데가 된다."""
    import math
    z = next(z for z in api.get("/api/zones").json() if z["id"] == site["a"])
    assert (z["stop_x"], z["stop_y"], z["stop_yaw"]) == (5, 1, 0)
    new = {"name": "창고", "x1": 1, "y1": 3, "x2": -1, "y2": 1, "area_yaw": 0.04}  # 어느 모서리부터 찍어도 된다
    made = ok(api.post("/api/zones", json=new), 201)
    assert (made["stop_x"], made["stop_y"], made["stop_yaw"]) == (0, 2, 0.04)
    ok(api.post("/api/zones", json=new), 409)  # 같은 이름
    ok(api.patch(f"/api/zones/{made['id']}", json={"name": "A구역"}), 409)
    assert ok(api.patch(f"/api/zones/{made['id']}", json={"name": "창고"}))["name"] == "창고"
    ok(api.post("/api/zones", json={**new, "name": "얇음", "x2": 1.1}), 400)
    # 45도 기울어진 직사각형에서 두 점이 한 변과 나란하면 폭이 0이다
    ok(api.post("/api/zones", json={"name": "선", "x1": 0, "y1": 0, "x2": 2, "y2": 2, "area_yaw": math.pi / 4}), 400)
    ok(api.patch(f"/api/zones/{made['id']}", json={"x1": 3}), 422)  # 일부 좌표만
    moved = ok(api.patch(f"/api/zones/{made['id']}", json={"x1": 0, "y1": 0, "x2": 4, "y2": 2, "area_yaw": 0}))
    assert (moved["stop_x"], moved["stop_y"]) == (2, 1)
    # 배송이 가고 있는 구역은 지울 수 없다
    d = order(api, site)
    ok(api.delete(f"/api/zones/{site['a']}"), 409)
    press(api, d, "cancel", {"requested_by": "3"})
    ok(api.delete(f"/api/zones/{site['a']}"))
    ok(api.delete(f"/api/zones/{site['a']}"), 404)
    assert site["a"] not in [z["id"] for z in api.get("/api/zones").json()]


def test_zone_without_area(api, site, mongo):
    """영역 칸이 생기기 전에 만든 구역: 목록에는 있지만 호출할 수 없고, 다시 지정하면 쓸 수 있다."""
    old = {"session_id": "2026-12-29", "mode": "낮", "name": "옛구역", "stop_x": 0, "stop_y": 0, "stop_yaw": 0}
    mongo.get_collection("zone_list").database.command(
        "insert", "zone_list", documents=[old], bypassDocumentValidation=True)
    z = next(z for z in api.get("/api/zones").json() if z["name"] == "옛구역")
    assert z["x1"] is None
    ok(api.post("/api/deliveries", json={"material_id": site["glove"], "quantity": 1, "dest_zone": z["id"], "marker_id": "3"}), 400)
    ok(api.patch(f"/api/zones/{z['id']}", json={"name": "새이름"}), 400)
    ok(api.patch(f"/api/zones/{z['id']}", json={"x1": 0, "y1": 0, "x2": 2, "y2": 2, "area_yaw": 0}))
    ok(api.post("/api/deliveries", json={"material_id": site["glove"], "quantity": 1, "dest_zone": z["id"], "marker_id": "3"}), 201)


def test_zone_on_map(api, site):
    """맵이 있으면 로봇이 설 수 없는 자리는 거절한다. 방은 (1, 1)부터 (4, 3)까지."""
    w, h, res = 100, 80, 0.05
    rows = [254 if 20 <= c < 80 and 20 <= h - 1 - r < 60 else 0 for r in range(h) for c in range(w)]
    form = {"name": "방", "resolution": res, "origin_x": 0, "origin_y": 0, "origin_yaw": 0}
    ok(api.post("/api/maps", data=form, files={"pgm_file": ("m.pgm", b"P5\n100 80\n255\n" + bytes(rows))}), 201)
    at = lambda n, x, y, s: ok(api.post("/api/zones", json={"name": n, "x1": x - .5, "y1": y - .5, "x2": x + .5, "y2": y + .5}), s)
    at("안", 2.5, 2, 201)
    at("위쪽 벽 근처", 2.5, 2.75, 201)
    for x, y in ((2.5, 2.9), (0.5, 2), (1.1, 2), (30, 2), (2.5, -5)):
        at("벽", x, y, 400)


def test_robot_feed(api, site, sent, monkeypatch):
    """실시간 위치와 카메라는 메모리의 값을 보내고 DB에는 쓰지 않는다."""
    import time
    from app.core import ros_feed
    robot("robot4", x=0); robot("robot5", x=9)
    before = api.get("/api/robots").json()
    monkeypatch.setitem(ros_feed.poses, "robot4", {"pos_x": 7.0, "pos_y": 1.0, "pos_yaw": 0.5})
    monkeypatch.setattr(ros_feed, "connected", {"robot4"})
    with api.websocket_connect("/ws/cctv") as ws:
        a, b = ws.receive_json()["robots"]
    assert (a["pos_x"], a["pos_yaw"], a["connected"]) == (7, 0.5, True)
    assert (b["pos_x"], b["connected"]) == (None, False)
    assert (a["moving"], a["docked"], b["moving"], b["docked"]) == (None, None, None, None)
    # 속도와 도킹 여부: (받은 시각, 마지막으로 움직인 시각), (받은 시각, 도킹 중인지)
    t = time.monotonic()
    monkeypatch.setattr(ros_feed, "motions", {"robot4": (t, t), "robot5": (t, t - 3)})
    monkeypatch.setattr(ros_feed, "docks", {"robot4": (t, False), "robot5": (t, True)})
    with api.websocket_connect("/ws/cctv") as ws:
        a, b = ws.receive_json()["robots"]
    assert (a["moving"], a["docked"], b["moving"], b["docked"]) == (True, False, False, True)
    monkeypatch.setattr(ros_feed, "motions", {"robot4": (t - 9, t - 9)})  # 끊긴 지 오래되면 모르는 것
    monkeypatch.setattr(ros_feed, "docks", {"robot4": (t - 9, True)})
    assert ros_feed.moving("robot4") is None and ros_feed.docked("robot4") is None
    with api.websocket_connect("/ws/admin") as ws:
        assert [r["pos_x"] for r in ws.receive_json()["robots"]] == [7, None]
    assert api.get("/api/robots").json() == before
    monkeypatch.setitem(ros_feed.poses, "robot5", {"pos_x": 0.5, "pos_y": 0.0, "pos_yaw": 0.0})
    order(api, site)
    assert sent[0][0] == ["robot5"]  # 지금 더 가까운 로봇
    with api.websocket_connect("/ws/camera/robot4") as ws:
        assert "오지 않습니다" in ws.receive_json()["detail"] and ros_feed.viewers["robot4"] == 1
        monkeypatch.setitem(ros_feed.frames, "robot4", (time.monotonic(), b"one"))
        assert ws.receive_bytes() == b"one"
        ros_feed.frames["robot4"] = (time.monotonic(), b"two")
        assert ws.receive_bytes() == b"two"
        assert "detail" in ws.receive_json()
    for _ in range(60):
        if ros_feed.viewers["robot4"] == 0:
            break
        time.sleep(0.1)
    assert ros_feed.viewers["robot4"] == 0  # 화면을 닫으면 그만 받는다
    with api.websocket_connect("/ws/camera/none") as ws:
        assert "detail" in ws.receive_json()
