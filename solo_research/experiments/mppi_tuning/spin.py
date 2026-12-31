"""헛돈 각도를 잰다. 헛돈 각도 = 돈 각도 합 - 꼭 돌아야 하는 각도(목표 쪽으로 + 도착 방향으로).  사용: spin.py <결과 이름>"""
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))


def turns(a, goal_yaw=None):
    y = np.unwrap(a[:, 3])
    way = math.atan2(a[-1, 2] - a[0, 2], a[-1, 1] - a[0, 1])
    need = abs(math.remainder(way - y[0], 2 * math.pi)) + abs(math.remainder(y[-1] - way, 2 * math.pi))
    return math.degrees(np.abs(np.diff(y)).sum()), max(0.0, math.degrees(np.abs(np.diff(y)).sum() - need))


def main(name):
    rows = list(csv.DictReader(open(os.path.join(HERE, 'result', name + '.csv'), encoding='utf8')))
    print('| 묶음 | 상황 | 도착 | 충돌 | 시간 s | 헛돈 각도 중앙 | 최악 | 360도 넘게 헛돎 | 멈춤 s | 최소 거리 m | 복구 |\n' + '|---' * 11 + '|')
    for key in sorted({(r['controller'], r['scene']) for r in rows}):
        own, extra, still = [r for r in rows if (r['controller'], r['scene']) == key], [], []
        for r in own:
            a = np.load(os.path.join(HERE, 'result', name + '_raw', f"{key[0]}_{key[1]}_{r['block']}.npz"))['rows']
            extra.append(turns(a)[1])
            v = np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2])) / np.maximum(np.diff(a[:, 0]), 1e-3)
            still.append(float((np.diff(a[:, 0]) * (v < 0.02)).sum()))
        num = lambda k: np.array([float(r[k]) for r in own])
        print(f"| {key[0]} | {key[1]} | {sum(r['success'] == '1' for r in own)}/{len(own)} | {int(num('collision').sum())} | {np.median(num('time_s')):.1f} | {np.median(extra):.0f} | {max(extra):.0f} | {sum(e > 360 for e in extra)} | {np.median(still):.1f} | {np.median(num('min_gap')):.2f} | {int(num('recov').sum())} |")


if __name__ == '__main__':
    main(sys.argv[1])
