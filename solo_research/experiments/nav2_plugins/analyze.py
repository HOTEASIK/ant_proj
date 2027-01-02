"""주행 실험 판정. 사용: analyze.py <tune|screen|main> [결과 CSV]
기준은 실험계획서.md 5~7절과 같다. 결과를 본 뒤에 바꾸지 않는다."""
import csv, itertools, os, sys
import numpy as np
from scipy.stats import beta, friedmanchisquare, wilcoxon
SC = ('T1', 'T2', 'T3', 'T4')
# 상황마다 채워야 하는 횟수
BLOCKS = dict(tune=4, screen=4, main=30)
# 최고 속도 기준, 그리고 이보다 작은 차이는 동점으로 보는 값들 (거리 m, 가감속, 회전 흔들림 비율, CPU %)
V_MIN, GAP_TIE, ACC_TIE, WZ_TIE, CPU_TIE = 0.27, 0.05, 0.05, 0.20, 5.0
# num: 값 목록, med: 중앙값, of: 그 방식(과 상황)의 결과만, fails: 실패 수, hits: 충돌 수
num = lambda R, k: np.array([float(r[k]) for r in R if r[k] not in ('', 'nan')])
med = lambda R, k: float(np.median(num(R, k))) if len(num(R, k)) else float('nan')
of = lambda R, c, s=None: [r for r in R if r['controller'] == c and (s is None or r['scene'] == s)]
fails = lambda R: sum(r['success'] == '0' for r in R)
hits = lambda R: sum(r['collision'] == '1' for r in R)
names = lambda R: sorted({r['controller'] for r in R}, key=lambda c: (c != 'DWB', c))


def stopped(R, c):
    """본선에서 더 돌릴 필요가 없는가: 충돌 1회, 또는 한 상황에서 실패 4회 (30회 중 4회면 90%를 넘을 수 없음)"""
    return hits(of(R, c)) > 0 or any(fails(of(R, c, s)) >= 4 for s in SC)


# 정한 횟수를 다 채웠는가
def complete(R, stage):
    return bool(R) and all(len({r['block'] for r in of(R, c, s)}) >= BLOCKS[stage] for c in names(R) if not (stage == 'main' and stopped(R, c)) for s in (('T1',) if stage == 'tune' else SC))


def reason(R, c, stage):
    """탈락 이유. 통과면 빈 문자열"""
    X = of(R, c); v = med(of(R, c, 'T1'), 'vmax')
    if hits(X): return f'충돌 {hits(X)}회'
    if stage in ('tune', 'screen') and not v >= V_MIN: return f'최고 속도 {v:.2f} m/s (기준 {V_MIN})'
    if stage == 'tune': return f'복구 {int(num(X, "recov").sum())}회' if num(X, 'recov').sum() else f'실패 {fails(X)}회' if fails(X) else ''
    if stage == 'screen': return f'실패 {fails(X)}회' if fails(X) >= 2 else ''
    # 본선: 상황마다 성공률이 90% 이상이어야 한다
    for s in SC:
        Y = of(R, c, s)
        if Y and fails(Y) / len(Y) > 0.10 + 1e-9: return f'{s} 성공률 {100 * (1 - fails(Y) / len(Y)):.0f}%'
    return ''


def judge(R, stage):
    """(좋은 순서의 통과 목록, {탈락: 이유}, {순위 근거})"""
    # 먼저 탈락을 거르고, 남은 것을 하나씩 순위에 넣는다
    out = {c: w for c in names(R) if (w := reason(R, c, stage))}; left = [c for c in names(R) if c not in out]; order, why = [], {}
    if stage == 'tune': return sorted(left, key=lambda c: med(of(R, c), 'acc95')), out, why
    val = lambda c, k: med([r for r in of(R, c) if r['scene'] != 'T1'] if k == 'min_gap' else of(R, c), k)
    while left:                                          # 가장 좋은 것과 동점인 후보만 남기며 다음 기준으로 넘어간다
        t, step = left, '동점이라 DWB 유지' if 'DWB' in left else '동점'
        # 보는 차례: 최소 거리 → 가감속 → 회전 흔들림 → CPU. 안전을 가장 먼저 본다
        for k, sign, tie, label in (('min_gap', -1, GAP_TIE, '최소 거리'), ('acc95', 1, ACC_TIE, '가감속'), ('wz_rough', 1, None, '회전 흔들림'), ('cpu_pct', 1, CPU_TIE, 'CPU')):
            v = {c: sign * val(c, k) for c in t}; b = min(v.values()); lim = tie if tie is not None else WZ_TIE * abs(b)
            t = [c for c in t if v[c] - b < lim or v[c] == b]
            if len(t) == 1: step = label; break
        w = t[0]; why[w] = step if len(left) > 1 else '남은 하나'; order.append(w); left = [c for c in left if c != w]
    return order, out, why


def ci(k, n):
    """비율의 95% 신뢰구간 (Clopper-Pearson)"""
    return (0. if k == 0 else beta.ppf(.025, k, n - k + 1), 1. if k == n else beta.ppf(.975, k + 1, n - k))


# 결과표, 판정, 짝 비교를 화면에 쓴다
def report(R, stage):
    C = names(R); K = ('min_gap', 'time_s', 'acc95', 'wz_rough', 'vmax', 'cpu_pct')
    print(f'# {stage}: {len(R)}회, 방식 {len(C)}개\n'); print('| 방식 | 상황 | 횟수 | 성공 (95% 구간) | 충돌 | 멈춘 로봇에 사람이 부딪힘 | 최소 거리 m | 시간 s | 가감속 | 회전 흔들림 | 최고 속도 | CPU % |\n' + '|---' * 12 + '|')
    for c in C:
        for s in SC:
            X = of(R, c, s)
            if not X: continue
            ok = len(X) - fails(X); lo, hi = ci(ok, len(X)); print(f'| {c} | {s} | {len(X)} | {ok}/{len(X)} ({100 * lo:.0f}–{100 * hi:.0f}%) | {hits(X)} | {sum(r["bumped"] == "1" for r in X)} | ' + ' | '.join(f'{med(X, k):.2f}' for k in K) + ' |')
    order, out, why = judge(R, stage); print('\n탈락:', '; '.join(f'{c} ({w})' for c, w in out.items()) or '없음')
    if not complete(R, stage): print('**아직 횟수를 다 채우지 못했다. 아래 순위는 참고용이고 판정이 아니다.**')
    for i, c in enumerate(order): print(f'{i + 1}위: {c}' + (f' ({why[c]})' if c in why else ''))
    if not order: print('통과한 방식이 없다. 가장 나은 것을 고르지 않고 원인을 고친 뒤 다시 한다.')
    if stage == 'main' and len(order) > 1:
        print('\n짝 비교 (성공한 묶음만, Holm 보정 p)')
        for k in ('min_gap', 'time_s', 'acc95', 'wz_rough'):
            # 모두 성공한 같은 조건끼리만 견준다
            T = {c: {(r['scene'], r['block']): float(r[k]) for r in of(R, c) if r['success'] == '1' and (k != 'min_gap' or r['scene'] != 'T1')} for c in order}
            key = sorted(set.intersection(*(set(t) for t in T.values()))); M = np.array([[T[c][q] for q in key] for c in order])
            if len(key) < 6: print(k, '묶음 부족'); continue
            line = f'{k}: 묶음 {len(key)}' + (f', Friedman p={friedmanchisquare(*M).pvalue:.2g}' if len(order) > 2 else ''); P = []
            # 두 방식씩 견주고, 여러 번 시험한 만큼 p를 엄하게 고친다 (Holm)
            for i, j in itertools.combinations(range(len(order)), 2):
                d = M[i] - M[j]; P.append([wilcoxon(d).pvalue if np.any(d) else 1., order[i], order[j], np.median(d)])
            P.sort(); m = 0.
            for q, x in enumerate(P): m = max(m, min(1., x[0] * (len(P) - q))); line += f' | {x[1]}−{x[2]} {x[3]:+.3f} (p={m:.2g})'
            print(line)
    return order


def load(f): return list(csv.DictReader(open(f))) if os.path.exists(f) else []


if __name__ == '__main__':
    st = sys.argv[1]; f = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'result', st + '.csv'); R = load(f)
    if not R: sys.exit(f'결과가 없음: {f}')
    report(R, st)
