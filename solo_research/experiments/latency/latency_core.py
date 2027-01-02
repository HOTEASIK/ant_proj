"""지연 계산. ROS를 쓰지 않는다. 시각은 초, 지연은 ms."""
from typing import NamedTuple

import numpy as np


class Msg(NamedTuple):
    arrival: float      # PC가 기록한 시각
    stamp: float        # 메시지 안의 시각 (header.stamp)


def first_arrival(msgs):
    """시각표 → 처음 도착한 시각. 속도 제한 노드는 같은 시각표를 되풀이해 보낼 때가 있다."""
    # 같은 시각표가 여러 번 오면 처음 것만 쓴다
    first = {}
    for m in msgs:
        if m.stamp > 0:                         # 0이면 시각표를 채우지 않은 메시지
            first.setdefault(m.stamp, m.arrival)
    return first


def match(src, dst):
    """같은 시각표끼리 짝지어 (앞 단계 도착 시각, 걸린 ms)를 낸다. 짝이 없으면 뺀다."""
    # 속도 명령은 단계를 지나도 시각표(stamp)가 그대로다. 그래서 같은 명령을 단계마다 찾을 수 있다
    a, b = first_arrival(src), first_arrival(dst)
    return [(t, (b[stamp] - t) * 1e3) for stamp, t in a.items() if stamp in b]


def summary(ms):
    """중앙값, 99%, 최대. 값이 없으면 None."""
    if not len(ms):
        return None
    p50, p99 = np.percentile(ms, [50, 99])
    return {'n': len(ms), 'p50': float(p50), 'p99': float(p99), 'max': float(max(ms))}


def sensor_loss(msgs):
    """빠진 메시지의 비율 (0–1). 시각표 간격의 중앙값을 주기로 본다."""
    gaps = np.diff([m.stamp for m in msgs])
    period = float(np.median(gaps)) if len(gaps) else 0.0
    if period <= 0:
        return 0.0
    # 간격이 주기의 세 배면 그 사이 두 개가 빠진 것이다
    lost = int(np.maximum(np.round(gaps / period) - 1, 0).sum())
    return lost / (len(msgs) + lost)


# 가장 오래 걸린 k개
def slowest(pairs, k=5):
    return sorted(pairs, key=lambda p: -p[1])[:k]
