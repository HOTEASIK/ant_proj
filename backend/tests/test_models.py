"""models와 core/config.py의 COLLECTIONS(DB 규칙)가 같은지 확인한다."""
import pytest
from bson import ObjectId
from pydantic import ValidationError

from conftest import run

from app.core.database import create_collections
from app.models.aruco import ArucoLog
from app.models.delivery import Delivery
from app.models.map import Map
from app.models.material import Material
from app.models.mode import ModeLog
from app.models.robot import TurtleStatus, TurtleStatusLog
from app.models.worker import Worker
from app.models.zone import Zone

MODELS = {"turtle_status": TurtleStatus, "turtle_status_log": TurtleStatusLog, "material_list": Material,
          "zone_list": Zone, "map_list": Map, "mode_log": ModeLog, "delivery_log": Delivery,
          "worker_list": Worker, "aruco_log": ArucoLog}


def same(model, rule, where):
    fields = model.model_fields
    assert set(fields) == set(rule["properties"]) - {"_id"}, where
    assert {k for k, f in fields.items() if f.is_required()} == set(rule["required"]), where
    for key, sub in rule["properties"].items():
        if "enum" in sub:
            for value in [*sub["enum"], "없는값"]:
                try:
                    model.to_changes({key: value})
                    accepted = True
                except ValidationError:
                    accepted = False
                assert accepted == (value in sub["enum"]), (where, key, value)
        inner = sub.get("items", sub) if sub.get("bsonType") == "array" else sub
        if "properties" in inner:
            kind = fields[key].annotation
            same((getattr(kind, "__args__", None) or (kind,))[0], inner, f"{where}.{key}")


def test_models_match_db(server, mongo):  # server가 켜지면서 컬렉션을 만든다
    rules = {c["name"]: c["options"]["validator"]["$jsonSchema"] for c in mongo.list_collections()}
    assert set(rules) == set(MODELS)
    for name, model in MODELS.items():
        same(model, rules[name], name)


def test_create_only_missing(api, mongo):
    mongo.mode_log.drop()
    mongo.worker_list.drop()
    kept = mongo.zone_list.insert_one({"session_id": "2026-12-29", "mode": "낮", "name": "A구역",
                                       "x1": 0, "y1": 0, "x2": 1, "y2": 1, "area_yaw": 0,
                                       "stop_x": 0, "stop_y": 0, "stop_yaw": 0}).inserted_id
    run(create_collections)
    run(create_collections)  # 여러 번 불러도 괜찮다
    made = {c["name"]: c["options"] for c in mongo.list_collections()}
    assert set(made) == set(MODELS) and made["mode_log"]["validator"]
    assert mongo.worker_list.index_information()["worker_id_1"]["unique"]
    assert mongo.zone_list.find_one()["_id"] == kept


def test_partial_changes():
    oid = ObjectId()
    assert Delivery.to_changes({"robot_id": str(oid), "robot_id_2": None}) == {"robot_id": oid, "robot_id_2": None}
    assert Material.to_changes({"robot_count": None}) == {"robot_count": None}
    for bad in ({"quantity": 0}, {"no_such": 1}, {"material_id": None}):
        with pytest.raises((ValidationError, ValueError)):
            Delivery.to_changes(bad)
