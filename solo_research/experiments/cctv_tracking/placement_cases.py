#!/usr/bin/env python3
"""웹캠 배치 케이스를 같은 조건으로 평가하고, 케이스별 그림과 한눈에 보는 그림을 만든다. 하나를 고르지는 않는다.
사용: python placement_cases.py <map.yaml> <저장 폴더> [케이스 번호, 예: 9,10] [비교 그림 이름]
시야·가림 계산은 placement_final.py의 앞부분(자리 탐색 전까지)을 그대로 실행해서 쓴다.
평가에는 자리를 찾을 때와 다른 난수(5000번부터, 5분 × 20번)를 쓴다.
"""
import json, math, sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

MAP, OUT = sys.argv[1], Path(sys.argv[2]); OUT.mkdir(exist_ok=True, parents=True)
SRC = (Path(__file__).parent / 'placement_final.py').read_text().split('\nL = search()')[0]
SRC = SRC.replace('runs=10, T=1500):', 'runs=20, T=1500, base=5000):').replace('default_rng(1000 + s)', 'default_rng(base + s)')
assert 'base + s' in SRC and 'base=5000' in SRC
PILLAR = '((X < .30) & (Y > 3.9) & (Y < 4.85))'                               # 높은 벽 목록의 끝. 여기에 칸막이를 더하면 높은 가벽이 된다
HIGH = SRC.replace(PILLAR, PILLAR + ' | ((X < 1.95) & (Y > 4.78) & (Y < 4.95))').replace('>= .5 for q in C', '>= .25 for q in C').replace('cams, A = [], []', 'C.append(np.array((2.93, 4.35))); cams, A = [], []')
assert 'C.append(np.array((2.93' in HIGH
assert HIGH.count('1.95') == 1 and '.25 for q in C' in HIGH
W0, A0 = 0, 1                                                                # WC720, APC930
SAME = [(.08, .08, 45, W0), (.08, 8.52, 315, W0)]
CASES = [  # 번호, 이름, 높이, [(x, y, 방향, 종류)]
    ('1', '같은 벽 양 끝', 1.5, SAME), ('2', '같은 벽 양 끝', 2.0, SAME),
    ('3', '대각선', 1.5, [(2.98, .38, 135, W0), (.08, 8.52, 315, W0)]), ('4', '대각선', 2.0, [(2.98, .38, 135, W0), (.08, 8.52, 315, W0)]),
    ('5', '사각지대 없음', 1.5, [(2.93, 1.38, 120, W0), (2.93, 7.88, 240, W0)]), ('6', '사각지대 없음', 2.0, [(2.93, 1.38, 120, W0), (2.93, 7.88, 240, W0)]),
    ('7', '웹캠 섞기', 1.5, [(.08, 8.02, 315, W0), (2.98, .38, 120, A0)]), ('8', '웹캠 섞기', 2.0, [(2.98, .38, 135, W0), (.48, 8.88, 300, A0)]),
    ('기준A', '3대', 1.5, SAME + [(2.93, 2.88, 120, A0)]), ('기준B', '3대', 2.0, SAME + [(2.93, 2.88, 120, A0)]),
    # 바닥 90% 이상이 보이는 조합 중 웹캠끼리 가장 가까운 것 (2026-12-30 사용자 요청)
    ('9', '한 자리', 1.5, [(.33, 4.03, 315, W0), (.33, 4.03, 45, W0)]), ('10', '한 자리', 2.0, [(.33, 4.03, 315, W0), (.33, 4.03, 45, W0)]),
    ('11', '50cm 간격', 1.5, [(.28, 4.53, 315, W0), (.33, 4.03, 45, W0)]), ('12', '50cm 간격', 2.0, [(.28, 4.53, 315, W0), (.33, 4.03, 45, W0)]),
    ('13', '50cm 간격 섞기', 1.5, [(.28, 4.53, 315, W0), (.33, 4.03, 60, A0)]), ('14', '50cm 간격 섞기', 2.0, [(.28, 4.53, 315, W0), (.33, 4.03, 60, A0)]),
    # 두 대 모두 오른쪽 위 (x 2 m, y 7 m 이상). 15·16은 90% 이상 중 가장 가까운 것, 17·18은 가장 넓게 보는 것
    ('15', '오른쪽 위 한 자리', 1.5, [(2.93, 7.38, 150, W0), (2.93, 7.38, 240, W0)]), ('16', '오른쪽 위 한 자리', 2.0, [(2.93, 7.38, 150, W0), (2.93, 7.38, 240, W0)]),
    ('17', '오른쪽 위 1.5m 간격', 1.5, [(2.98, 8.88, 240, W0), (2.93, 7.38, 240, W0)]), ('18', '오른쪽 위 1.5m 간격', 2.0, [(2.98, 8.88, 225, W0), (2.93, 7.38, 240, W0)]),
    # 1대만 쓸 때. 왼쪽 아래·왼쪽 위는 가림이 적은 자리, 오른쪽 위는 그 구역에서 가장 넓게 보는 자리
    ('19', '1대 왼쪽 아래', 1.5, [(.08, .58, 45, W0)]), ('20', '1대 왼쪽 아래', 2.0, [(.08, .58, 45, W0)]),
    ('21', '1대 왼쪽 위', 1.5, [(.08, 8.02, 315, W0)]), ('22', '1대 왼쪽 위', 2.0, [(.08, 8.02, 315, W0)]),
    ('23', '1대 오른쪽 위', 1.5, [(2.93, 8.38, 240, W0)]), ('24', '1대 오른쪽 위', 2.0, [(2.93, 8.38, 225, W0)]),
    # 칸막이 자리에 높은 가벽이 있을 때 (마지막 값 True). 25가 조건(두 대 모두 위쪽 방 오른쪽, 통로를 막지 않음)에 맞는 최적
    ('25', '가벽 최적', 2.0, [(2.93, 8.78, 225, W0), (2.93, 5.53, 225, W0)], True), ('26', '가벽 최적 자리', 1.5, [(2.93, 8.78, 225, W0), (2.93, 5.53, 225, W0)], True),
    ('27', '가벽 통로 바로 옆', 2.0, [(2.93, 8.78, 225, W0), (2.93, 5.03, 225, W0)], True), ('28', '가벽 위쪽 방 양쪽', 2.0, [(.08, 8.68, 315, W0), (2.93, 5.53, 225, W0)], True),
    ('29', '가벽 방마다 1대', 2.0, [(2.93, 8.78, 225, W0), (.08, .08, 45, W0)], True), ('30', '가벽 이전 배치(18)', 2.0, [(2.98, 8.88, 225, W0), (2.93, 7.38, 240, W0)], True),
    # 가벽 아래로 50 cm까지 내려가도 될 때 (y 4.34 m까지). 31이 최적
    ('31', '가벽 아래 50cm 최적', 2.0, [(2.93, 8.78, 225, W0), (2.93, 4.35, 225, W0)], True), ('32', '1번을 25cm 내림', 2.0, [(2.93, 8.53, 225, W0), (2.93, 4.35, 225, W0)], True),
    ('33', '31과 같은 자리', 1.5, [(2.93, 8.78, 225, W0), (2.93, 4.35, 225, W0)], True), ('34', '가벽 바로 아래', 2.0, [(2.93, 8.78, 225, W0), (2.93, 4.78, 225, W0)], True)]
ONLY = sys.argv[3].split(',') if len(sys.argv) > 3 else [c[0] for c in CASES[:10]]; TAG = sys.argv[4] if len(sys.argv) > 4 else ''
CASES = [c for c in CASES if c[0] in ONLY]
F = lambda n, b=True: ImageFont.truetype(f'/usr/share/fonts/truetype/nanum/NanumGothic{"Bold" if b else ""}.ttf', n)
COL = [(30, 60, 200), (180, 0, 180)]; DOT = [(220, 60, 60), (255, 170, 0), (60, 170, 80)]
S, ML, MT, FW, FH = 190, 400, 170, 3.3, 9.2                                  # px/m, 왼쪽·위 여백, 그리는 범위 (m)

def draw(g, num, name, h, sel, m):
    cams, A, P = g['cams'], g['A'], g['P']; w, hh = int(FW * S) + 2 * ML, int(FH * S) + MT + 330
    o = Image.new('RGB', (w, hh), 'white'); d = ImageDraw.Draw(o); px = lambda x, y: (ML + (x + .12) * S, MT + (9.08 - y) * S)
    r = g['res'] / 2
    for M, c in ((g['wall'], (125, 125, 125)), (g['tall'], (0, 0, 0))):
        for x, y in zip(g['X'][M], g['Y'][M]):
            if -.12 <= x <= 3.18 and -.12 <= y <= 9.08: a, b = px(x - r, y + r), px(x + r, y - r); d.rectangle([*a, *b], fill=c)
    for p, k in zip(P, A[:, sel].sum(1)): x, y = px(*p); d.ellipse([x - 11, y - 11, x + 11, y + 11], fill=DOT[min(int(k), 2)])
    d.text((w / 2, 55), f'케이스 {num}. {name}' if num.isdigit() else f'{num}. {name}', font=F(54), fill='black', anchor='mm')
    kinds = ' + '.join(f'{n} {c}대' for n, c in (('WC720', sum(cams[s][5] == 0 for s in sel)), ('APC930', sum(cams[s][5] == 1 for s in sel))) if c)
    d.text((w / 2, 120), f'높이 {h:.1f} m  |  {kinds}' + (f'  |  간격 {min(math.dist(cams[a][1:3], cams[b][1:3]) for a in sel for b in sel if a < b):.2f} m' if len(sel) > 1 else ''), font=F(32, 0), fill='black', anchor='mm')
    used = {}
    for s in sel:
        _, x, y, yaw, fov, k, tilt = cams[s]; c = COL[int(k)]; X, Y = px(x, y); left = x < 1.5
        for a in (yaw - fov / 2, yaw + fov / 2): t = math.radians(a); d.line([(X, Y), (X + 1.0 * S * math.cos(t), Y - 1.0 * S * math.sin(t))], fill=c, width=6)
        t = math.radians(yaw); x2, y2 = X + 75 * math.cos(t), Y - 75 * math.sin(t); d.line([(X, Y), (x2, y2)], fill=c, width=9)
        d.polygon([(x2 + 24 * math.cos(t + q), y2 - 24 * math.sin(t + q)) for q in (0, 2.3, -2.3)], fill=c); d.ellipse([X - 18, Y - 18, X + 18, Y + 18], fill=c)
        bw, bh = 340, 352; bx = 20 if left else w - bw - 20; by = min(max(Y - bh / 2, MT), MT + FH * S - bh)
        if left in used and abs(by - used[left]) < bh + 15: by = used[left] + (bh + 15) * (1 if math.sin(math.radians(yaw)) < 0 else -1)   # 글 상자가 겹치면 보는 쪽으로 민다
        used[left] = by
        d.line([(bx + bw if left else bx, by + bh / 2), (X, Y)], fill=c, width=4); d.rounded_rectangle([bx, by, bx + bw, by + bh], 14, fill='white', outline=c, width=5)
        d.text((bx + 20, by + 14), g['NAME'][int(k)], font=F(32), fill=c); d.text((bx + 20, by + 56), f'높이 {h:.1f} m', font=F(46), fill='black'); d.text((bx + 20, by + 112), f'아래로 {int(tilt)}도', font=F(46), fill='black')
        d.text((bx + 20, by + 174), f'좌우 방향 {int(yaw)}도', font=F(29, 0), fill='black'); d.text((bx + 20, by + 212), f'화면 중앙 바닥 {h / math.tan(math.radians(tilt)):.1f} m', font=F(29, 0), fill='black')
        d.multiline_text((bx + 20, by + 256), f'{"왼쪽" if left else "오른쪽"} 벽 {round(100 * (x if left else 3.05 - x))} cm\n{"아래쪽" if y < 4.5 else "위쪽"} 벽 {round(100 * (y if y < 4.5 else 8.96 - y))} cm', font=F(29), fill=(200, 60, 0), spacing=8)
    y = MT + FH * S + 25
    for i, t in enumerate((f'작업자가 안 보인 시간: 지나가는 사람 2명 {m["unseen2"]:.1f}%, 4명 {m["unseen4"]:.1f}%',
                           f'가장 긴 가림(4명): {m["max4"]:.1f}초   |   발이 보이는 바닥: {m["cover"]:.0f}%   |   60도 이상 다른 두 방향: {m["two"]:.0f}%',
                           f'1대가 꺼지면 안 보인 시간(4명): 최대 {m["fail4"]:.0f}%' if 'fail4' in m else f'작업자 혼자일 때 안 보인 시간: {m["unseen0"]:.1f}%  |  웹캠이 꺼지면 아무것도 못 봄')):
        d.text((w / 2, y + 30 + i * 62), t, font=F(38 if i == 0 else 32, i == 0), fill='black', anchor='mm')
    x = w / 2 - 560
    for c, t in zip(DOT[::-1], ('2대 이상이 봄', '1대만 봄', '발이 안 보임')):
        d.ellipse([x, y + 218, x + 26, y + 244], fill=c); d.text((x + 38, y + 231), t, font=F(28, 0), fill='black', anchor='lm'); x += 270
    d.text((x, y + 231), '회색 낮은 벽 0.4 m, 검정 높은 벽', font=F(28, 0), fill='black', anchor='lm')
    return o

R, IM = [], []; envs = {}; J = OUT / f'케이스{TAG}.json'
OLD = {c['case']: c for c in json.loads(J.read_text())} if J.exists() else {}                 # 자리가 같으면 저장된 평가를 다시 쓴다 (계산 조건을 바꾸면 json을 지운다)
for num, name, h, poses, *high in CASES:
    key = (h, bool(high))
    if key not in envs:
        sys.argv = ['x', MAP, str(OUT), str(h)]; g = {'__name__': 'env'}; exec(HIGH if high else SRC, g); envs[key] = g
    g = envs[key]; cams, np = g['cams'], g['np']; sel = []
    for x, y, yaw, k in poses:
        q = np.where((cams[:, 3] == yaw) & (cams[:, 5] == k), np.hypot(cams[:, 1] - x, cams[:, 2] - y), 9); assert q.min() < (.15 if num == '30' else .03), (num, x, y, q.min()); sel.append(int(q.argmin()))
    pose = [dict(cam=g['NAME'][int(q[5])], x=round(float(q[1]), 2), y=round(float(q[2]), 2), yaw=int(q[3]), tilt=int(q[6])) for q in cams[sel]]
    old = OLD.get(num, {})
    if old.get('cams') == pose and old['height'] == h: m = {k: v for k, v in old.items() if k not in ('case', 'name', 'height', 'cams')}
    else:
        c = g['ratios'](sel); o2, o4 = g['occl'](sel, 2), g['occl'](sel, 4)
        fail = [g['occl'](sel[:i] + sel[i + 1:], 4)['unseen'] for i in range(len(sel))] if len(sel) > 1 else None
        m = dict(unseen2=o2['unseen'], unseen4=o4['unseen'], located4=o4['located'], p95_4=o4['p95'], max4=o4['max'], cover=100 * c[0], two=100 * c[2], **(dict(fail4=max(fail)) if fail else dict(unseen0=g['occl'](sel, 0)['unseen']))); m = {k: round(float(v), 1) for k, v in m.items()}
    R.append(dict(case=num, name=name, height=h, **m, cams=pose))
    im = draw(g, num, name, h, sel, m); im.save(OUT / f'케이스{num}_{name.replace(" ", "")}_{h:.1f}m.png'); IM.append(im); print(num, name, h, m, flush=True)
w, h = IM[0].size; k = .42; w, h = int(w * k), int(h * k); n = (len(IM) + 1) // 2; o = Image.new('RGB', (w * n, h * 2), 'white')
for i, im in enumerate(IM): o.paste(im.resize((w, h), Image.LANCZOS), (i // 2 * w, i % 2 * h))                  # 위 1.5 m, 아래 2.0 m
o.save(OUT / f'한눈에_비교{TAG}.png'); (OUT / f'케이스{TAG}.json').write_text(json.dumps(R, ensure_ascii=False, indent=1))
