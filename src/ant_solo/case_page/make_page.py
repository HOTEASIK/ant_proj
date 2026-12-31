"""케이스별 상황 페이지(HTML 한 파일)를 만든다.  사용: python3 make_page.py [저장할 파일]

위쪽 그림: record_cases.py가 실제 주행 순서를 돌린 기록
아래쪽 그림: Gazebo 가림 단계 실험(solo_research/experiments/nav2_plugins)에서 달린 자취
보고서:   report.py가 실험 결과 파일을 읽어 만든다
"""
import csv
import json
import os
import sys

import numpy as np

import record_cases as rec
import report
import tuning_report

EXPERIMENT = os.path.join(rec.HERE, '..', '..', '..', 'solo_research', 'experiments', 'nav2_plugins')
sys.path.insert(0, EXPERIMENT)
import arena        # noqa: E402
import gap_stage    # noqa: E402

BLOCK = 2000        # 그림에 쓰는 묶음. 세 방식과 여섯 단계의 출발 조건이 모두 같다
METHODS = (('MPPI_s2a5', 'MPPI'), ('Graceful', 'Graceful'), ('RPP', 'RPP'))

# 상태 → (띠의 색 종류, 설명)
STATES = {
    ('출발 확인', ''): ('ready', '배터리, 지도, 정지 잠금, 위치, 둘레를 확인한다'),
    ('경로 요청', ''): ('ready', '경로를 요청한다'),
    ('출발 대기', ''): ('ready', '경로를 받고 출발 시각을 기다린다'),
    ('주행 중', ''): ('go', '경로를 따라 달린다'),
    ('주행 중', 'LATE'): ('go', '계획보다 뒤처져서 절반 속도로 달린다'),
    ('막힘', 'OBSTACLE'): ('wait', '앞이 막혀 멈춘다. 비키는지 5초 동안 본다'),
    ('막힘', 'BLOCKED'): ('wait', '지나갈 길이 없다. 막힌 횟수를 하나 올리고 안전지대로 돌아가기로 한다'),
    ('막힘', 'SENSOR_LOST'): ('stop', '앞이 안 보이므로 멈춘다'),
    ('재시도 대기', 'BLOCKED'): ('wait', '안전지대에서 30초 기다린다'),
    ('위치 잃음', 'LOST'): ('stop', '멈춰서 위치를 다시 찾는다. 30초까지 기다린다'),
    ('경로 이탈', 'OFF_PATH'): ('stop', '경로에서 35 cm 넘게 벗어나 멈춘다'),
    ('사람 호출', 'LOST'): ('stop', '위치를 못 찾아 사람을 부른다'),
}
RESULTS = {
    'ARRIVED': '목표에 도착했다',
    'LOW_BATTERY': '배터리가 모자라 출발하지 않는다',
    'BLOCKED': '세 번 막혀서 그만둔다. 임무는 실패로 끝난다',
    'STOP_CMD': '달리던 목표를 취소하고 잠긴 채로 기다린다',
    'LOST': '임무는 실패로 끝난다',
}

# 케이스마다 쓰는 글: 함수, 묶음, 이름, 무슨 상황, 로봇의 판단, 관련 파일
TEXTS = [
    (rec.normal, '기준', '아무 일도 없을 때', '길이 비어 있다. 이 길이 다른 케이스와 비교할 기존 경로다.',
     '출발해도 되는지 확인하고, 경로를 받아 끝까지 따라간다.', 'drive_logic.py'),
    (rec.low_battery, '출발 전', '배터리가 부족할 때', '배터리가 8% 남았다.',
     '목표까지 갈 만큼에 여유 10%를 더한 값보다 적으면 출발하지 않는다. 가다가 길에 서는 것을 막는다.', 'depart_check.py'),
    (rec.person_at_start, '출발 전', '바로 앞에 사람이 서 있을 때', '출발하려는데 50 cm 앞에 사람이 있다가 14초 뒤에 비킨다.',
     '소리를 내며 기다린다. 비키면 그때 경로를 받아 출발한다. 30초가 넘으면 사람을 부르지만 계속 기다린다.', 'depart_check.py'),
    (rec.box_on_path, '길이 막힘', '길 가운데 상자가 있을 때', '기존 경로 위에 상자가 하나 놓여 있고, 옆으로 지나갈 자리가 있다.',
     '멈춰서 5초를 본다. 안 비키면 상자를 피하는 경로를 새로 받아 돌아간다.', 'wait_clear.py'),
    (rec.person_crossing, '길이 막힘', '사람이 앞을 지나갈 때', '달리는 중에 사람이 앞을 가로질러 간다.',
     '멈췄다가, 사람이 지나가면 가던 경로를 그대로 이어서 간다. 새 경로를 받지 않으므로 거의 늦지 않는다.', 'wait_clear.py'),
    (rec.door_blocked_then_open, '길이 막힘', '문이 막혔다가 열릴 때', '하나뿐인 문 앞에 짐이 있다. 70초에 누군가 치운다.',
     '돌아갈 길도 없으므로 넓은 자리(안전지대)로 돌아가 30초 기다렸다가 다시 간다. 후진은 하지 않는다.', 'drive_logic.py'),
    (rec.door_blocked_forever, '길이 막힘', '문이 끝까지 막혀 있을 때', '하나뿐인 문이 계속 막혀 있다.',
     '안전지대로 돌아가 기다리고 다시 가 본다. 세 번 막히면 그만두고 실패를 알린다.', 'drive_logic.py'),
    (rec.unseen_object, '길이 막힘', '카메라에 안 보이는 물체가 있을 때', '가까운 물체는 깊이 카메라에 안 보인다. 충돌 방지 노드가 바퀴를 막아 로봇이 움직이지 않는다.',
     '가라고 했는데 10초 동안 움직이지 않으면 막힌 것으로 본다. 5초를 더 보고 경로를 새로 받는다.', 'drive_logic.py'),
    (rec.stop_button, '정지', '정지 버튼을 눌렀을 때', '달리는 중에 작업자가 정지 버튼을 누르고, 8초 뒤에 관제 담당자가 재개를 승인한다.',
     '로봇 안의 정지 잠금이 바퀴를 바로 멈춘다. 관제 담당자가 재개를 승인해야 풀리고, 출발 명령도 다시 받아야 한다.', 'safety_lock.py'),
    (rec.pc_signal_lost, '정지', 'PC와 통신이 끊겼을 때', '달리는 중에 와이파이가 8초 동안 끊긴다. 로봇 쪽의 동작만 보여 준다.',
     '0.5초 만에 멈추고 1.5초 만에 스스로 잠근다. 통신이 돌아와도 저절로 출발하지 않는다.', 'safety_lock.py'),
    (rec.position_lost_found, '고장', '위치를 잃었다가 찾을 때', '지도와 LiDAR가 맞는 정도(일치율)가 0.4로 떨어졌다가 10초 뒤에 돌아온다.',
     '0.7보다 낮은 상태가 1초 이어지면 멈춘다. 0.8 이상으로 1초 이어지면 그 자리에서 경로를 새로 받는다.', 'localize_check.py'),
    (rec.position_lost_forever, '고장', '위치를 끝내 못 찾을 때', '일치율이 돌아오지 않는다.',
     '30초 동안 찾아보고, 못 찾으면 사람을 부른다. 어디 있는지 모르는 채로는 움직이지 않는다.', 'localize_check.py'),
    (rec.camera_lost, '고장', '깊이 카메라가 끊겼을 때', '카메라 값이 10초 동안 오지 않는다.',
     '1초 넘게 새 값이 없으면 멈춘다. 값이 다시 오면 가던 경로를 이어서 간다.', 'drive_logic.py'),
    (rec.pushed_aside, '고장', '옆으로 밀려났을 때', '달리는 중에 누군가 로봇을 옆으로 50 cm 민다.',
     '경로에서 35 cm 넘게 벗어난 채 1초가 지나면 멈추고, 지금 자리에서 경로를 새로 받는다.', 'drive_logic.py'),
]


BACK = {
    '경로 요청': '안전지대로 돌아가는 경로를 요청한다',
    '출발 대기': '돌아가는 경로를 받고 출발 시각을 기다린다',
    '주행 중': '안전지대로 돌아간다',
}


def explain(event, going_back):
    """기록 한 줄 → (누가, 보여 줄 글)"""
    if 'note' in event:
        return '밖', event['note']
    if 'noplan' in event:
        return '로봇', '남은 자리로는 지나갈 수 없어 경로를 못 만든다'
    if 'result' in event:
        return '끝', RESULTS[event['result']]
    if going_back and event['state'] in BACK:
        return '로봇', BACK[event['state']]
    return '로봇', STATES[event['state'], event['reason']][1]


def segments(events, end):
    """기록 → 시간 띠. [시작, 끝, 상태 이름, 색 종류]"""
    out = []

    def add(t, name, kind):
        if out:
            out[-1][1] = t
        out.append([t, end, name, kind])

    for event in events:
        if 'result' in event:
            if event['result'] == 'STOP_CMD':
                add(event['t'], '잠김', 'stop')
            elif event['result'] == 'ARRIVED':
                add(event['t'], '도착', 'done')
            elif event['result'] == 'LOST':
                continue                    # '사람 호출'을 계속 보여 준다
            else:
                add(event['t'], '그만둠', 'stop')
        elif 'state' in event and event['state'] != '대기':
            add(event['t'], event['state'], STATES[event['state'], event['reason']][0])
    return [s for s in out if s[1] > s[0] or s is out[-1]]


def make_case(row):
    run, group, name, what, why, code = row
    r = run()
    data = rec.summary(r)
    log = []
    going_back = False                      # 안전지대로 돌아가는 중인가
    for event in data['events']:
        if event.get('state') == '대기':
            continue                        # 바로 뒤의 결과와 같은 말이다
        who, text = explain(event, going_back)
        if 'state' in event:
            if event['state'] == '막힘':
                going_back = event['reason'] == 'BLOCKED'
            elif event['state'] == '재시도 대기':
                going_back = False
        log.append([event['t'], who, text])
    last = [e for e in data['events'] if 'result' in e][-1]
    return dict(id=run.__name__, group=group, name=name, what=what, why=why, code=code, time=data['time'],
                length=data['length'], gap=data['gap'], ok=last['ok'], end=RESULTS[last['result']], frames=data['frames'],
                plans=data['plans'], log=log, segs=segments(data['events'], data['time']))


def make_gaps():
    """가림 단계 실험의 자취와 10회 결과"""
    with open(os.path.join(EXPERIMENT, 'result', 'gap.csv')) as table:
        rows = list(csv.DictReader(table))
    out = []
    for scene, width in gap_stage.GAPS.items():
        runs = []
        for method, label in METHODS:
            same = [r for r in rows if r['controller'] == method and r['scene'] == scene]
            shown = next(r for r in same if int(r['block']) == BLOCK)
            track = np.load(os.path.join(EXPERIMENT, 'result', 'gap_raw', f'{method}_{scene}_{BLOCK}.npz'))['rows'][:, 1:3]
            arrived = [float(r['time_s']) for r in same if r['success'] == '1']
            runs.append(dict(name=label, xy=rec.thin(track), ok=shown['success'] == '1', hit=shown['collision'] == '1',
                             count=len(same), arrived=len(arrived), hits=sum(r['collision'] == '1' for r in same),
                             time=round(float(np.median(arrived)), 1) if arrived else None,
                             gap=round(min(float(r['min_gap']) for r in same), 2)))
        condition = gap_stage.condition(scene, BLOCK)
        out.append(dict(width=width, bar=condition['bar'], goal=condition['goal'][:2], runs=runs))
    return out


def main():
    target = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/Desktop/AMR_케이스별_상황.html')
    data = dict(walls=arena.walls().round(3).tolist(), parked=arena.PARKED, robot=arena.R_ROBOT, start=rec.START, goal=rec.GOAL,
                cases=[make_case(row) for row in TEXTS], gaps=make_gaps())
    with open(os.path.join(rec.HERE, 'template.html'), encoding='utf8') as page:
        html = page.read()
    text = json.dumps(data, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/')
    with open(target, 'w', encoding='utf8') as page:
        page.write(html.replace('<!--REPORT-->', report.build() + tuning_report.build()).replace('/*DATA*/null', text))
    print('만듦:', target, f'{os.path.getsize(target) / 1000:.0f} KB, 케이스 {len(data["cases"])}개')


if __name__ == '__main__':
    main()
