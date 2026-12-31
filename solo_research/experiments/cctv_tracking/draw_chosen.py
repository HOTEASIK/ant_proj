#!/usr/bin/env python3
"""고른 배치(케이스 31, 높은 가벽)를 설치용 그림 한 장으로 만든다: 왼쪽은 위에서 본 그림, 오른쪽은 옆에서 본 높이.
사용: python draw_chosen.py   (먼저 placement_cases.py로 케이스 31을 만들어 둔다) → results/확정배치.png
"""
import json, math
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

D = Path(__file__).parent / 'results'; F = lambda n, b=True: ImageFont.truetype(f'/usr/share/fonts/truetype/nanum/NanumGothic{"Bold" if b else ""}.ttf', n)
case = next(c for c in json.loads((D / '케이스별' / '케이스_가벽아래50cm.json').read_text()) if c['case'] == '31')
plan = Image.open(D / '케이스별' / '케이스31_가벽아래50cm최적_2.0m.png').convert('RGB')
S, ML, MT = 190, 400, 170                                                    # placement_cases.py의 축척과 여백
BL, OR, GR = (30, 60, 200), (200, 60, 0), (90, 90, 90)
POLES = [(2.955, 8.81), (2.955, 4.38)]                                      # 삼각대 기둥 (arena_world/generate_mdf_arena_cctv.py와 같음)
W, H = plan.width + 960, plan.height; o = Image.new('RGB', (W, H), 'white'); o.paste(plan, (0, 0)); d = ImageDraw.Draw(o)
d.rectangle([0, 0, W, MT - 12], fill='white')
d.text((W / 2, 52), '웹캠 2대 설치 배치 (케이스 31, 가운데 가벽이 높을 때)', font=F(56), fill='black', anchor='mm')
d.text((W / 2, 118), 'WC720 2대  |  렌즈 높이 2.0 m  |  웹캠 사이 4.43 m  |  2번은 가벽에서 아래로 약 50 cm', font=F(36, 0), fill='black', anchor='mm')
px = lambda x, y: (ML + (x + .12) * S, MT + (9.08 - y) * S)
for i, c in enumerate(case['cams']):
    X, Y = px(c['x'], c['y']); d.ellipse([X - 23, Y - 23, X + 23, Y + 23], fill=BL, outline='white', width=3); d.text((X, Y), str(i + 1), font=F(30), fill='white', anchor='mm')
    by = max(Y - 176, MT); d.text((1067 + 318, by + 32), f'{i + 1}번', font=F(32), fill=BL, anchor='rm')
for n, x in (('robot3', 1.11), ('robot4', 2.53)):                            # 도크 자리
    X, Y = px(x, 8.53); d.ellipse([X - 34, Y - 34, X + 34, Y + 34], outline=GR, width=5); d.text((X, Y + 50), n, font=F(24), fill=GR, anchor='mm', stroke_width=5, stroke_fill='white')

def side(top, i, c, pole):
    """카메라가 보는 방향으로 자른 옆모습."""
    s, x0, g = 165, plan.width + 185, top + 560; h, tilt = case['height'], c['tilt']; t = math.radians(tilt); half = math.atan(math.tan(math.radians(44)) * 9 / 16)
    P = lambda u, z: (x0 + u * s, g - z * s); L = P(0, h)
    d.text((x0 - 145, top), f'{i + 1}번 웹캠 (옆에서 본 모습)', font=F(38), fill=BL)
    near, far = h / math.tan(t + half), min(h / math.tan(t - half), 4.4)
    zf = h - far * math.tan(t - half); d.polygon([L, P(near, 0), P(far, 0), P(far, zf)], fill=(225, 233, 255))
    d.line([P(-.5, 0), P(4.5, 0)], fill='black', width=5)
    d.line([P(0, .1), P(0, 1.8)], fill='black', width=8); d.line([P(0, 1.8), L], fill='black', width=4)
    for u in (-.14, .14): d.line([P(u, 0), P(0, .45)], fill='black', width=5)
    m = h / math.tan(t); q = P(m, 0)
    for k in range(0, 40, 2): d.line([(L[0] + (q[0] - L[0]) * k / 40, L[1] + (q[1] - L[1]) * k / 40), (L[0] + (q[0] - L[0]) * (k + 1) / 40, L[1] + (q[1] - L[1]) * (k + 1) / 40)], fill=BL, width=4)
    d.line([L, P(1.1, h)], fill=GR, width=2); d.arc([L[0] - 110, L[1] - 110, L[0] + 110, L[1] + 110], 0, tilt, fill=OR, width=5)
    d.text((L[0] + 128, L[1] + 34), f'아래로 {tilt}도', font=F(32), fill=OR, anchor='lm')
    d.rounded_rectangle([L[0] - 20, L[1] - 14, L[0] + 12, L[1] + 14], 5, fill=BL)
    a = x0 - 75; d.line([(a, g), (a, L[1])], fill=OR, width=4)
    for yy in (g, L[1]): d.line([(a - 12, yy), (a + 12, yy)], fill=OR, width=4)
    d.text((a - 10, (g + L[1]) / 2), f'{h:.1f} m', font=F(32), fill=OR, anchor='rm', stroke_width=4, stroke_fill='white')
    yy = g + 32; d.line([(L[0], yy), (q[0], yy)], fill=OR, width=4)
    for xx in (L[0], q[0]): d.line([(xx, yy - 12), (xx, yy + 12)], fill=OR, width=4)
    d.text(((L[0] + q[0]) / 2, yy + 28), f'화면 중앙 바닥까지 {m:.2f} m', font=F(30), fill=OR, anchor='mm')
    d.text((x0 - 145, g + 90), f'렌즈 위치  x {c["x"]:.2f}, y {c["y"]:.2f} m    방향 {c["yaw"]}도', font=F(30, 0), fill='black')
    d.text((x0 - 145, g + 132), f'기둥 중심  오른쪽 벽 {100 * (3.05 - pole[0]):.0f} cm, 위쪽 벽 {100 * (8.96 - pole[1]):.0f} cm', font=F(30, 0), fill='black')
    d.text((x0 - 145, g + 174), f'발밑에서 {near:.1f} m 안쪽 바닥은 안 보임 (화면 가운데 기준)', font=F(30, 0), fill='black')
for i, c in enumerate(case['cams']): side(210 + i * 880, i, c, POLES[i])
x = plan.width + 40
d.multiline_text((x, 1960), '방향: 오른쪽 0도, 위쪽 90도, 왼쪽 180도, 아래쪽 270도\n좌표: 왼쪽 아래 안쪽 구석이 (0, 0)\n삼각대 다리 반경 14 cm. 다리 하나는 왼쪽을 향하게 둔다\n모든 값은 계산이며 실물 확인 전이다', font=F(29, 0), fill='black', spacing=14)
o.save(D / '확정배치.png'); print(o.size)
