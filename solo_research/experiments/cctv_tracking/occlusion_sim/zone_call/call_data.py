"""웹 호출과 DB의 더미 데이터. 칸 이름은 '로직 요약.drawio'의 DB 쪽(turtle_delivery)과 게이트웨이 쪽(POST /api/missions)을 따른다.

번호, 자재, 무게, 정차 위치는 모두 시험용으로 지어낸 값이다.
도면의 zone_list에는 구역 경계를 넣을 칸이 없다(도면의 '아직 모르는 것'). 그래서 x_min … y_max를 더했다 [제안].
"""
from zone_goal import Zone

# 적재함 무게도 적재 한도에 들어간다
PAYLOAD_MAX_KG, BOX_KG = 5.0, 0.5       # 적재 한도는 결정된 값, 적재함 무게는 가정
W = 3.05                                # 경기장 안쪽 너비 m
# [플로우차트 3쪽] "구역 자료". 구역 수 → (이름, 경계 y_min, y_max, 정차 위치 x y yaw). 시험용으로 나눈 값
SPLIT = {2: [('위쪽 방', 4.85, 8.96, (1.6, 6.6, -1.57)), ('아래쪽 방', 0.0, 4.85, (1.6, 2.6, -1.57))],
         4: [('A구역', 6.9, 8.96, (1.9, 7.5, 3.14)), ('B구역', 4.85, 6.9, (1.6, 5.9, 3.14)), ('C구역', 2.4, 4.85, (1.6, 3.5, 3.14)), ('D구역', 0.0, 2.4, (1.6, 1.3, 3.14))]}


def dummy_db(n_zones):
    oid = lambda kind, i: f'{kind:08x}{i:016x}'; base = dict(session_id='2026-12-31', mode='낮')
    return dict(
        worker_list=[dict(_id=oid(1, i), **base, worker_id=w, name=f'작업자 {w}', marker_id=m) for i, (w, m) in enumerate([(101, '7'), (102, '12'), (103, '23')])],
        zone_list=[dict(_id=oid(2, i), **base, name=n, stop_x=s[0], stop_y=s[1], stop_yaw=s[2], x_min=0.0, y_min=a, x_max=W, y_max=b) for i, (n, a, b, s) in enumerate(SPLIT[n_zones])],
        material_list=[dict(_id=oid(3, i), mode='낮', name=n, total_qty=q, available_qty=q, robot_count=1, pickup_x=0.75, pickup_y=7.6, pickup_yaw=3.14, geometry=None, property=dict(mass_kg=m, material='steel', solid=True))
                       for i, (n, q, m) in enumerate([('BOLT-M12', 20, 0.6), ('BRACKET-A', 6, 1.5)])],
        turtle_status=[dict(_id=oid(4, 0), **base, name='robot4', state='대기', emergency_stop=False, battery=90, pos_x=2.53, pos_y=8.53, updated_at=None)],
        delivery_log=[])


def zones(db):
    return [Zone(z['name'], (z['x_min'], z['y_min'], z['x_max'], z['y_max']), (z['stop_x'], z['stop_y'], z['stop_yaw'])) for z in db['zone_list']]


def find(rows, **k):
    return next((r for r in rows if all(r[a] == b for a, b in k.items())), None)


def post_mission(db, worker_id, material, quantity, zone):
    """작업자 화면의 POST /api/missions. marker_id는 화면이 아니라 로그인 정보에서 채운다."""
    return dict(material_id=find(db['material_list'], name=material)['_id'], quantity=quantity, dest_zone=find(db['zone_list'], name=zone)['_id'], marker_id=find(db['worker_list'], worker_id=worker_id)['marker_id'])


# [플로우차트 1쪽] "할 수 있는 임무인가?". 배터리와 경로는 여기서 보지 않는다. 배터리는 ant_solo의 depart_check.py가 출발 전에 본다
def accept(db, q, now):
    """게이트웨이와 임무 노드의 확인. 받으면 delivery_log에 '요청됨'을 쌓고 재고를 줄인다. 응답은 CallRobot.srv의 이름을 따른다."""
    m, no = find(db['material_list'], _id=q['material_id']), lambda why: dict(accepted=False, mission_id='', reason=why)
    if m is None or q['quantity'] < 1: return no('WRONG_ITEM')
    if not find(db['zone_list'], _id=q['dest_zone']) or not find(db['worker_list'], marker_id=q['marker_id']): return no('NOT_FOUND')
    if q['quantity'] > m['available_qty']: return no('SHORT_ITEM')
    if BOX_KG + q['quantity'] * m['property']['mass_kg'] > PAYLOAD_MAX_KG: return no('OVERWEIGHT')
    m['available_qty'] -= q['quantity']; i = f"{5:08x}{len(db['delivery_log']):016x}"
    # [플로우차트 3쪽] 시각은 date가 아니라 숫자(초)이고, eta_at은 채우는 곳이 아직 없다
    db['delivery_log'].append(dict(_id=i, session_id='2026-12-31', mode='낮', **q, robot_id=None, robot_id_2=None, status='요청됨', requested_at=now, eta_at=None, departed_at=None, arrived_at=None, completed_at=None, fail_reason=None))
    return dict(accepted=True, mission_id=i, reason='')
