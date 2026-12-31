#!/usr/bin/env python3
"""작업자가 구역(위쪽 방, 아래쪽 방)을 옮긴 뒤에도 같은 작업자로 이어졌는지 센다.
사용: ~/YOLO/.venv/bin/python zones.py <녹화 폴더> --seeds 7,8,9 [--scenes room,up] [--out 결과.json]
성공: 경계를 넘은 뒤 5초 안에 0.5 m 안의 위치를 "보임"으로 내고, 그 뒤 틀린 위치를 1초 넘게 내지 않음."""
import argparse, json
from pathlib import Path

import numpy as np

LINE, WITHIN = 4.85, 5.0                                  # 가벽의 y m, 다시 이어야 하는 시간 s


# 구역은 가벽을 기준으로 위아래 둘뿐이다
def zone(y):
    return '아래쪽' if y < LINE else '위쪽'


def crossings(t, state, xy, W):
    """경계를 넘은 때마다 {to, at, ok, delay, bad_s}. delay는 넘은 뒤 처음 맞힐 때까지의 시간."""
    t, xy, W = np.asarray(t), np.asarray(xy), np.asarray(W); vis = np.array([s == 'VISIBLE' for s in state]); err = np.linalg.norm(xy - W, axis=1)
    cut = [i for i in range(1, len(t)) if zone(W[i, 1]) != zone(W[i - 1, 1])]; out = []
    for i, j in zip(cut, cut[1:] + [len(t)]):
        good = np.flatnonzero(vis[i:j] & (err[i:j] < .5)); delay = float(t[i + good[0]] - t[i]) if len(good) else None
        bad = float((vis[i:j] & (err[i:j] >= .5)).sum() * (t[1] - t[0]))
        out.append(dict(to=zone(W[i, 1]), at=round(float(t[i]), 1), ok=delay is not None and delay <= WITHIN and bad < 1.0, delay=None if delay is None else round(delay, 1), bad_s=round(bad, 1), after=round(100 * float((vis[i:j] & (err[i:j] < .5)).mean()), 1)))
    return out


# 지도 추적기와 기준(ByteTrack)을 같은 녹화로 비교한다
def main():
    import evaluate as ev
    from scenes import ZONE
    a = argparse.ArgumentParser(); a.add_argument('rec', type=Path); a.add_argument('--seeds', default='7,8,9'); a.add_argument('--scenes', default=','.join(ZONE)); a.add_argument('--out', type=Path); a = a.parse_args(); R = []
    for n in a.scenes.split(','):
        for s in a.seeds.split(','):
            d = a.rec / f'{n}_{s}'; tr = json.loads((d / 'truth.json').read_text()); cams = ev.Camera.from_sdf(d / 'world.sdf'); rows, _ = ev.detect(d, cams, tr, ev.WEIGHTS); F = tr['frames']
            t = [f['t'] for f in F]; W = np.array([f['people']['worker'][:2] for f in F]); st, xy, _, _ = ev.ours(cams, tr, rows)
            for m, (q, p) in {'지도': (st, xy), '기준': ev.baseline(cams, tr, rows)}.items():
                for c in crossings(t, q, p, W): R.append(dict(scene=n, seed=int(s), method=m, **c)); print(f"{n + '_' + s:10}{m} → {c['to']:4} {c['at']:5}초  {'성공' if c['ok'] else '실패'}  다시 이음 {c['delay']}초  틀린 위치 {c['bad_s']}초  끝까지 {c['after']}%", flush=True)
    for m in ('지도', '기준'):
        q = [r for r in R if r['method'] == m]; print(m, sum(r['ok'] for r in q), '/', len(q))
    if a.out: a.out.write_text(json.dumps(R, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
