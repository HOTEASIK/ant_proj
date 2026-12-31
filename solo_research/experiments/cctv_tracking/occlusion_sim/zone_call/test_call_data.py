"""call_data.py 시험: 로직 요약.drawio 양식의 더미 호출과 DB."""
# 플로우차트에서 보는 곳: 1쪽 "할 수 있는 임무인가?"와 3쪽의 값
from call_data import accept, dummy_db, post_mission, zones

NOW = '2026-12-31T15:00:00'


def call(n=2, qty=2, zone=0, worker=101, material=0):
    db = dummy_db(n); q = post_mission(db, worker, db['material_list'][material]['name'], qty, db['zone_list'][zone]['name']); return db, q, accept(db, q, NOW)


def test_request_has_only_the_fields_of_the_flowchart():
    db, q, _ = call(); assert set(q) == {'material_id', 'quantity', 'dest_zone', 'marker_id'} and isinstance(q['marker_id'], str)


def test_accepted_call_becomes_a_delivery_log():
    db, q, r = call(); d, = db['delivery_log']
    assert r == dict(accepted=True, mission_id=d['_id'], reason='') and d['status'] == '요청됨' and d['requested_at'] == NOW and d['robot_id'] is None
    assert set(d) == {'_id', 'session_id', 'mode', 'material_id', 'quantity', 'dest_zone', 'marker_id', 'robot_id', 'robot_id_2', 'status', 'requested_at', 'eta_at', 'departed_at', 'arrived_at', 'completed_at', 'fail_reason'}


def test_stock_goes_down():
    db, _, _ = call(qty=2); m = db['material_list'][0]; assert m['available_qty'] == m['total_qty'] - 2


def test_refusals_leave_no_record():
    for change, why in ((dict(quantity=999), 'SHORT_ITEM'), (dict(quantity=0), 'WRONG_ITEM'), (dict(material_id='x'), 'WRONG_ITEM'), (dict(dest_zone='x'), 'NOT_FOUND'), (dict(marker_id='49'), 'NOT_FOUND'), (dict(quantity=9), 'OVERWEIGHT')):
        db = dummy_db(2); q = post_mission(db, 101, db['material_list'][0]['name'], 1, db['zone_list'][0]['name']) | change
        assert accept(db, q, NOW) == dict(accepted=False, mission_id='', reason=why) and not db['delivery_log'], why


def test_two_and_four_zones_cover_the_arena_without_overlap():
    for n in (2, 4):
        z = zones(dummy_db(n)); assert len(z) == n
        for y in (.3, 1.5, 3., 4.5, 5.5, 7.5, 8.8): assert sum(q.box[1] <= y < q.box[3] for q in z) == 1
        for q in z: assert q.box[0] < q.stop[0] < q.box[2] and q.box[1] < q.stop[1] < q.box[3]
