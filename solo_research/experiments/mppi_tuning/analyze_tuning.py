"""조정 결과를 회귀 분석과 PCA로 풀이하고, 용도별로 가장 좋은 묶음을 고른다. 규칙은 '고르는_기준.md'에 있다.

  source /opt/ros/jazzy/setup.bash
  /usr/bin/python3 analyze_tuning.py [결과 이름, 기본 tune]

만드는 것: result/<이름>_분석.md, result/<이름>_분석.png, result/<이름>_choice.json
"""
import csv
import json
import os
import sys

import numpy as np
from scipy.stats import t as student

HERE = os.path.dirname(os.path.realpath(__file__))
# 시험한 값 네 개. A~D는 표와 그림에서 쓰는 짧은 이름이다
FACTORS = {'A': ('PathAlignCritic.offset_from_furthest', '경로 맞춤을 켜는 거리(점)'), 'B': ('open_loop', '속도를 자기 명령으로 봄'),
           'C': ('temperature', '좋은 궤적에 집중하는 정도'), 'D': ('PathFollowCritic.cost_weight', '앞으로 가려는 힘')}
# 묶음마다 바꾼 값. 네 값의 16가지 조합 가운데 8가지만 달렸다 (부분 요인 실험).
# 그래서 두 값이 함께 내는 효과는 둘씩 섞여 나온다 (AB와 CD 등)
SETS = {'base': '', 'f_ad': 'AD', 'f_bd': 'BD', 'f_ab': 'AB', 'f_cd': 'CD', 'f_ac': 'AC', 'f_bc': 'BC', 'f_abcd': 'ABCD'}
# 잰 값: (이름, 단위, 작을수록 좋은가)
METRICS = {'time_s': ('걸린 시간', 's', True), 'min_gap': ('최소 거리', 'm', False), 'acc95': ('가감속', 'm/s²', True), 'wz_rough': ('회전 흔들림', '', True),
           'goal_err': ('도착 오차', 'm', True), 'off_95': ('경로 벗어남', 'm', True), 'still': ('멈춘 시간', 's', True)}
# 용도: 어떤 값을 얼마나 볼지. 결과를 보기 전에 정했다
CASES = {'fast': ('빠르게', {'time_s': 1.0}), 'gap': ('장애물에서 멀게', {'min_gap': 1.0}), 'smooth': ('부드럽게', {'acc95': 0.5, 'wz_rough': 0.5}),
         'balanced': ('고르게', {'time_s': 1 / 3, 'min_gap': 1 / 3, 'acc95': 1 / 6, 'wz_rough': 1 / 6})}
TIE = 0.25      # 점수 차이가 이보다 작으면 동점으로 보고 base, 그다음 바꾼 값이 적은 것을 고른다


def load(name):
    with open(os.path.join(HERE, 'result', name + '.csv'), encoding='utf8') as page:
        rows = list(csv.DictReader(page))
    # 기록을 다시 재는 일은 오래 걸리므로, 한 번 잰 것은 파일에 남겨 다시 쓴다
    cache = os.path.join(HERE, 'result', name + '_bag.json')
    known = json.load(open(cache, encoding='utf8')) if os.path.exists(cache) else {}
    import read_bag
    for row in rows:
        key = f"{row['controller']}_{row['scene']}_{row['block']}"
        if key not in known:
            m = read_bag.measure(os.path.join(HERE, 'result', 'bags', key))
            known[key] = {k: m[k] for k in ('off_95', 'still')}
        row.update(known[key])
    with open(cache, 'w', encoding='utf8') as page:
        json.dump(known, page)
    return rows


def matrix(rows, names):
    return np.array([[float(r[k]) for k in names] for r in rows])


def cells(rows):
    """같은 조건(상황 + 블록)끼리의 번호"""
    keys = sorted({(r['scene'], r['block']) for r in rows})
    return np.array([keys.index((r['scene'], r['block'])) for r in rows]), len(keys)


def center(Y, cell):
    """같은 조건의 평균을 뺀다. 상황이 쉬워서 좋은 것과 설정이 좋아서 좋은 것을 가른다."""
    return Y - np.array([Y[cell == c].mean(0) for c in cell])


def levels(rows):
    """값을 바꾸었으면 +1, 지금 값이면 -1"""
    return np.array([[1.0 if f in SETS[r['controller']] else -1.0 for f in FACTORS] for r in rows])


def regression(rows, y):
    # 네 값의 효과 + 둘씩 섞인 효과 + 조건마다의 평균을 한 식에 넣는다
    """y = 조건별 평균 + 네 값의 효과 + 두 값이 함께 내는 효과(둘씩 섞임). 효과 = 바꾼 값 - 지금 값."""
    X = levels(rows)
    pair = np.column_stack([X[:, 0] * X[:, 1], X[:, 0] * X[:, 2], X[:, 0] * X[:, 3]])
    cell, n = cells(rows)
    M = np.column_stack([X, pair, np.eye(n)[cell]])
    # 최소제곱으로 푼다. b가 효과의 절반이다 (값이 -1 → +1로 2만큼 바뀌므로)
    b, _, rank, _ = np.linalg.lstsq(M, y, rcond=None)
    left = y - M @ b
    free = len(y) - rank
    if rank < M.shape[1]:
        raise SystemExit('빠진 주행이 많아 효과를 가를 수 없음')
    # 효과의 표준오차. 신뢰구간과 p를 여기서 구한다
    se = np.sqrt(left @ left / free * np.diag(np.linalg.inv(M.T @ M)))
    # 설명력의 분모: 조건 평균만 뺐을 때 남는 차이
    inside = y - np.eye(n)[cell] @ np.linalg.lstsq(np.eye(n)[cell], y, rcond=None)[0]
    k = student.ppf(0.975, free)
    out = {name: dict(effect=2 * b[i], low=2 * (b[i] - k * se[i]), high=2 * (b[i] + k * se[i]), p=2 * student.sf(abs(b[i] / se[i]), free))
           for i, name in enumerate([*FACTORS, 'AB+CD', 'AC+BD', 'AD+BC'])}
    return out, 1 - (left @ left) / (inside @ inside)


def holm(ps):
    """여러 번 시험하면 우연히 맞는 것이 생기므로 p를 엄하게 고친다."""
    order, out, top = np.argsort(ps), np.zeros(len(ps)), 0.0
    for rank, i in enumerate(order):
        top = max(top, min(1.0, ps[i] * (len(ps) - rank)))
        out[i] = top
    return out


def good(rows, names):
    """조건 차이를 빼고 표준화한 뒤, 클수록 좋게 부호를 맞춘 값"""
    Z = center(matrix(rows, names), cells(rows)[0])
    Z = Z / Z.std(0, ddof=1)
    return Z * np.array([-1.0 if METRICS[k][2] else 1.0 for k in names])


# PCA. 값들이 함께 움직이는 방향(축)과, 축마다 설명하는 비율을 낸다
def pca(Z):
    _, s, V = np.linalg.svd(Z - Z.mean(0), full_matrices=False)
    # 축의 부호는 아무렇게나 나오므로, 가장 큰 값이 +가 되게 맞춘다
    V = V * np.sign(V[np.arange(len(V)), np.abs(V).argmax(1)])[:, None]
    return V, s ** 2 / (s ** 2).sum()


def gate(rows):
    """안전 문턱. 통과하지 못한 묶음과 이유"""
    of = {c: [r for r in rows if r['controller'] == c] for c in SETS}
    arrived = {c: np.mean([r['success'] == '1' for r in R]) if R else 0 for c, R in of.items()}
    out = {}
    for c, R in of.items():
        # 충돌이 한 번이라도 있거나 base보다 덜 도착하면 점수와 상관없이 뺀다
        hit = sum(r['collision'] == '1' for r in R)
        if hit:
            out[c] = f'충돌 {hit}회'
        elif arrived[c] < arrived['base'] - 1e-9:
            out[c] = f"도착 {arrived[c] * 100:.0f}% (base {arrived['base'] * 100:.0f}%)"
    return out


def choose(rows):
    """용도별 점수(묶음의 평균)와 고른 것"""
    names = list(METRICS)
    # 묶음의 점수 = 표준화한 값 × 용도별 무게의 합
    Z, who, bad = good(rows, names), np.array([r['controller'] for r in rows]), gate(rows)
    score = {case: {c: float((Z[who == c].mean(0) * np.array([w.get(k, 0) for k in names])).sum()) for c in SETS} for case, (_, w) in CASES.items()}
    pick = {}
    for case, value in score.items():
        # 안전 문턱을 통과한 것만 남긴다. 하나도 없으면 base로 돌아간다
        left = {c: v for c, v in value.items() if c not in bad} or {'base': value['base']}
        # 1등과 차이가 TIE보다 작으면 동점. 그 가운데 바꾼 값이 가장 적은 것을 고른다
        close = [c for c in left if max(left.values()) - left[c] < TIE]
        pick[case] = min(close, key=lambda c: (len(SETS[c]), -left[c]))
    return score, pick, bad


def report(name):
    rows = load(name)
    names = list(METRICS)
    # 도착한 주행만 회귀와 PCA에 쓴다. 실패한 주행은 시간 같은 값을 견줄 수 없다
    done = [r for r in rows if r['success'] == '1']
    fits = {k: regression(done, matrix(done, [k])[:, 0]) for k in names}
    # 값 7개 × 요인 4개 = 28번 시험하므로 p를 함께 고친다
    fixed = holm(np.array([fits[k][0][f]['p'] for k in names for f in FACTORS])).reshape(len(names), -1)
    V, share = pca(good(done, names))
    score, pick, bad = choose(rows)
    out = [f'# MPPI 조정 분석: {name}', '', f'시뮬레이션 {len(rows)}회. 회귀와 PCA는 도착한 {len(done)}회로 했다. 규칙은 `고르는_기준.md`.', '',
           '## 1. 회귀 분석: 어떤 값이 무엇을 바꾸나',
           '칸의 수는 값을 바꿨을 때 달라지는 양이고, 괄호는 95% 신뢰구간이다. **굵은 것**만 우연이 아니라고 볼 수 있다 (Holm으로 고친 p < 0.05). 설명력은 같은 조건 안의 차이 중 설정으로 설명되는 비율이다.', '',
           '| 잰 값 | ' + ' | '.join(f'{f} {FACTORS[f][1]}' for f in FACTORS) + ' | 설명력 |', '|---' * 6 + '|']
    for i, k in enumerate(names):
        fit, r2 = fits[k]
        cell = []
        for j, f in enumerate(FACTORS):
            e = fit[f]
            text = f"{e['effect']:+.3g} ({e['low']:+.3g} ~ {e['high']:+.3g})"
            cell.append(f'**{text}**' if fixed[i, j] < 0.05 else text)
        out.append(f"| {METRICS[k][0]} {METRICS[k][1]} ({'작을수록' if METRICS[k][2] else '클수록'} 좋음) | " + ' | '.join(cell) + f' | {r2 * 100:.0f}% |')
    out += ['', '두 값이 함께 내는 효과(p < 0.05, 고치지 않음): ' + (', '.join(f"{METRICS[k][0]} {p} {fits[k][0][p]['effect']:+.3g}" for k in names for p in ('AB+CD', 'AC+BD', 'AD+BC') if fits[k][0][p]['p'] < 0.05) or '없음'),
            '', '## 2. PCA: 잰 값들이 어떻게 묶이나', '모든 값을 클수록 좋게 바꿔 넣었다. 부호가 같으면 함께 좋아지고, 반대면 하나를 얻을 때 하나를 잃는다.', '',
            '| 축 | 설명하는 비율 | ' + ' | '.join(METRICS[k][0] for k in names) + ' |', '|---' * (2 + len(names)) + '|']
    out += [f'| {i + 1} | {share[i] * 100:.0f}% | ' + ' | '.join(f'**{v:+.2f}**' if abs(v) >= 0.4 else f'{v:+.2f}' for v in V[i]) + ' |' for i in range(3)]
    out += ['', '## 3. 용도별 점수', '점수 0은 8개 묶음의 평균이다. 클수록 좋다. ✔는 고른 것이다.', '',
            '| 묶음 | ' + ' | '.join(CASES[c][0] for c in CASES) + ' | 안전 문턱 |', '|---' * (2 + len(CASES)) + '|']
    out += [f'| {c} | ' + ' | '.join(f"{score[case][c]:+.2f}{' ✔' if pick[case] == c else ''}" for case in CASES) + f" | {bad.get(c, '통과')} |" for c in SETS]
    out += ['', '## 4. 묶음별 잰 값 (중앙값)', '', '| 묶음 | 도착 | ' + ' | '.join(METRICS[k][0] for k in names) + ' |', '|---' * (2 + len(names)) + '|']
    for c in SETS:
        R = [r for r in rows if r['controller'] == c]
        out.append(f"| {c} | {sum(r['success'] == '1' for r in R)}/{len(R)} | " + ' | '.join(f'{v:.3g}' for v in np.nanmedian(matrix(R, names), 0)) + ' |')
    text = '\n'.join(out) + '\n'
    with open(os.path.join(HERE, 'result', name + '_분석.md'), 'w', encoding='utf8') as page:
        page.write(text)
    with open(os.path.join(HERE, 'result', name + '_choice.json'), 'w', encoding='utf8') as page:
        json.dump(dict(pick=pick, score=score, gate=bad), page, ensure_ascii=False, indent=1)
    print(text)
    plot(name, fits, fixed, V, share, done, pick)


# 왼쪽: 값을 바꾸면 얼마나 달라지나 (열지도). 오른쪽: 묶음의 성격 (PCA 축 1, 2)
def plot(name, fits, fixed, V, share, rows, pick):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.family'] = 'NanumGothic'
    plt.rcParams['axes.unicode_minus'] = False
    names = list(METRICS)
    Z = good(rows, names)
    raw = center(matrix(rows, names), cells(rows)[0]).std(0, ddof=1)
    figure, (left, right) = plt.subplots(1, 2, figsize=(14, 6.2), constrained_layout=True)
    E = np.array([[fits[k][0][f]['effect'] / raw[i] * (-1 if METRICS[k][2] else 1) for f in FACTORS] for i, k in enumerate(names)])
    top = np.abs(E).max()
    left.imshow(E, cmap='RdBu', vmin=-top, vmax=top, aspect='auto')
    for i in range(len(names)):
        for j in range(4):
            e = fits[names[i]][0][list(FACTORS)[j]]['effect']
            left.text(j, i, f"{e:+.2g}{' *' if fixed[i, j] < 0.05 else ''}", ha='center', va='center', color='white' if abs(E[i, j]) > 0.6 * top else '#1a1a19')
    left.set_xticks(range(4), [f'{f}\n{FACTORS[f][1]}' for f in FACTORS])
    left.set_yticks(range(len(names)), [f'{METRICS[k][0]} {METRICS[k][1]}' for k in names])
    left.set_title('값을 바꾸면 얼마나 달라지나 (파랑 = 좋아짐, 빨강 = 나빠짐, * = 우연이 아님)')
    who, S = np.array([r['controller'] for r in rows]), Z @ V[:2].T
    for c in SETS:
        if not (who == c).any():
            continue
        x, y = S[who == c].mean(0)
        used = [CASES[k][0] for k in pick if pick[k] == c]
        right.scatter(x, y, s=70, color='#eb6834' if used else '#2a78d6', zorder=3)
        right.annotate(c + (f" ({', '.join(used)})" if used else ''), (x, y), xytext=(7, 7), textcoords='offset points')
    size = 0.9 * np.abs(np.array([S[who == c].mean(0) for c in SETS if (who == c).any()])).max() / np.abs(V[:2]).max()
    for i, k in enumerate(names):
        right.annotate('', V[:2, i] * size, (0, 0), arrowprops=dict(arrowstyle='->', color='#8a8a85'))
        right.text(*(V[:2, i] * size * 1.08), METRICS[k][0], color='#52514e', ha='center', fontsize=9)
    right.axhline(0, color='#d8d7d2', lw=1)
    right.axvline(0, color='#d8d7d2', lw=1)
    right.margins(0.18)
    right.set(xlabel=f'축 1 ({share[0] * 100:.0f}%)', ylabel=f'축 2 ({share[1] * 100:.0f}%)', title='묶음의 성격 (화살표 쪽으로 갈수록 그 값이 좋음, 주황 = 고른 것)')
    figure.savefig(os.path.join(HERE, 'result', name + '_분석.png'), dpi=110)


if __name__ == '__main__':
    sys.path.insert(0, HERE)
    report(sys.argv[1] if len(sys.argv) > 1 else 'tune')
