"""기록마다 최적화 지표를 계산하고, 같은 설정으로 반복한 편차를 보여 준다. 기준은 최적화_변수와_지표.md. 기록은 읽기만 한다.

  /usr/bin/python3 metrics.py ~/bags/mppi_real/*_robot_base_L{1,2,3}/
"""
import os
import sys

import numpy as np

import compare_runs as runs

# 차례로: 도착 오차 합격선(cm), 효율 목표(%), 출발 목표(초), 위치 튐(m)
GOAL_CM, EFFICIENCY, DEPART_S, JUMP_M = 25, 90, 5, 1.0      # 앞의 셋은 합격선과 목표, 마지막은 위치가 튀었다고 보는 거리
# 표의 칸: (값 이름, 제목, 소수점 자리)
COLUMNS = [('time', '시간 s', 1), ('efficiency', '효율 %', 0), ('stuck', '멈칫 s', 1), ('depart', '출발 s', 1), ('goal_cm', '도착오차 cm', 0), ('object_cm', '물체까지 cm', 0), ('delay', '지연 ms', 0)]


def jump(moves):
    """map→odom이 한 번에 가장 크게 바뀐 거리 (m). 크면 위치 추정이 튄 것"""
    p = np.array([one[1:3] for one in moves])
    return float(np.hypot(*np.diff(p, axis=0).T).max()) if len(p) > 1 else 0.0


def read(path):
    """기록의 첫 목표 하나"""
    # 읽기와 재기는 compare_runs.py의 것을 그대로 쓴다. 두 표의 숫자가 서로 달라지지 않게 하기 위해서다
    d = runs.read(path)
    rows = runs.measure(d)
    if not rows:
        raise SystemExit(f'달린 기록이 없음: {path}')
    row, speed = dict(rows[0]), runs.setup(d)['speed']
    # 첫 목표가 시작하고 끝난 시각
    when = next((a, e) for a, e, _ in runs.goals(d['status']))
    # 그 사이 바퀴(odom)가 달린 길이. 위치 추정이 튀어도 길이가 늘지 않는다
    p = np.array([one[2:4] for one in d['odom_base'] if when[0] <= one[0] <= when[1]])
    length = float(np.hypot(*np.diff(p, axis=0).T).sum())
    # 효율 = 쉬지 않고 최고 속도로 달렸을 때의 시간 ÷ 실제 시간
    return dict(row, name=os.path.basename(path), length=length, speed=speed, stuck=row['slow'], object_cm=100 * row['object'], jump=jump(d['map_odom']),
                efficiency=100 * length / (0.3 * speed / 100) / row['time'] if speed else np.nan)


def faults(row):
    """합격선에 어긋난 것"""
    out = [] if row['ok'] else ['도착 못 함']
    if row['ok'] and row['goal_cm'] > GOAL_CM:
        out.append(f'도착 오차 {row["goal_cm"]:.0f} cm')
    if row['jump'] > JUMP_M:
        out.append(f'위치가 {row["jump"]:.1f} m 튐')
    return out


def main():
    # 카메라 영상 폴더(_depth)는 주행 기록이 아니므로 뺀다
    paths = [os.path.abspath(os.path.expanduser(p)) for p in sys.argv[1:] if os.path.isdir(os.path.expanduser(p)) and not p.rstrip('/').endswith('_depth')]
    if not paths:
        sys.exit(__doc__)
    rows = [read(p) for p in paths]
    print('| 기록 | ' + ' | '.join(title for _, title, _ in COLUMNS) + ' | 합격선 |\n|' + '---|' * (len(COLUMNS) + 2))
    for row in rows:
        print(f"| {row['name']} | " + ' | '.join(f'{row[key]:.{n}f}' for key, _, n in COLUMNS) + f" | {', '.join(faults(row)) or '통과'} |")
    # 편차는 합격한 주행만으로 구한다
    good = [row for row in rows if not faults(row)]
    if len(good) > 1:
        print(f'\n통과한 {len(good)}회의 평균과 편차(최대 - 최소). 이보다 작은 차이는 나아졌다고 보지 않는다')
        for key, title, n in COLUMNS:
            v = [row[key] for row in good]
            print(f'  {title:12} 평균 {np.mean(v):.{n}f}   편차 {max(v) - min(v):.{n}f}')
    # 합격은 했지만 목표에 못 미친 것을 따로 알린다
    for row in good:
        weak = [text for bad, text in ((row['efficiency'] < EFFICIENCY, f"효율 {row['efficiency']:.0f}%"), (row['depart'] > DEPART_S, f"출발 {row['depart']:.1f}초")) if bad]
        if weak:
            print(f"  목표에 못 미침: {row['name']}: {', '.join(weak)}")
    print('\n접촉 여부와 실제 도착 오차는 기록으로 알 수 없다. 눈과 줄자로 적는다.')


if __name__ == '__main__':
    main()
