"""추천배치_원본.png에 웹캠별 기울기, 방향, 벽과 웹캠 사이 거리를 적어 추천배치.png로 저장한다. 사용: python label_tilt.py <결과 폴더>"""
import math, sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
D = Path(sys.argv[1]); S, L, R, T = 2, 470, 470, 110
f = lambda n, b=True: ImageFont.truetype(f'/usr/share/fonts/truetype/nanum/NanumGothic{"Bold" if b else ""}.ttf', n)
im = Image.open(D / '추천배치_원본.png').convert('RGB'); im = im.resize((im.width * S, im.height * S), 0)
o = Image.new('RGB', (im.width + L + R, im.height + T + 90), 'white'); o.paste(im, (L, T)); d = ImageDraw.Draw(o)
d.text((o.width / 2, 52), '웹캠 3대 설치 각도와 거리 (높이 1.5 m)', font=f(44), fill='black', anchor='mm')
BL, PU = (30, 60, 200), (180, 0, 180)
CAM = {'1': (.08, .08), '2': (.08, 8.52), 'A': (2.93, 2.88)}; PX = {'1': (27, 1088), '2': (27, 74), 'A': (369, 752)}
for a, b, t in (('1', '2', .60), ('1', 'A', .5), ('2', 'A', .5)):                      # 웹캠 사이 거리
    (x0, y0), (x1, y1) = [(L + PX[k][0] * S, T + PX[k][1] * S) for k in (a, b)]; n = int(math.hypot(x1 - x0, y1 - y0) / 24)
    for i in range(n): d.line([(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n), (x0 + (x1 - x0) * (i + .5) / n, y0 + (y1 - y0) * (i + .5) / n)], fill=(90, 90, 90), width=3)
    tx, ty = x0 + (x1 - x0) * t + (75 if a + b == '12' else 0), y0 + (y1 - y0) * t; m = f'{math.dist(CAM[a], CAM[b]):.2f} m'
    q = d.textbbox((tx, ty), m, font=f(34), anchor='mm'); d.rectangle([q[0] - 8, q[1] - 6, q[2] + 8, q[3] + 6], fill='white', outline=(90, 90, 90), width=2); d.text((tx, ty), m, font=f(34), fill='black', anchor='mm')
# 이름, 원본 그림의 px, 색, 기울기, 방향, 자리, 글 상자 왼쪽 위
for n, (x, y), c, tilt, yaw, pos, (bx, by) in (
    ('WC720 ②', (27, 74), BL, 30, 315, '왼쪽 벽 8 cm\n위쪽 벽 44 cm', (25, 150)),
    ('APC930', (369, 752), PU, 25, 120, '오른쪽 벽 12 cm\n아래쪽 벽 288 cm', (L + im.width + 40, T + 1380)),
    ('WC720 ①', (27, 1088), BL, 30, 45, '왼쪽 벽 8 cm\n아래쪽 벽 8 cm', (25, T + 1800))):
    X, Y = L + x * S, T + y * S; w, h = 390, 345; left = bx < X
    d.line([(bx + w if left else bx, by + h // 2), (X, Y)], fill=c, width=4)
    d.rounded_rectangle([bx, by, bx + w, by + h], 16, fill='white', outline=c, width=5)
    d.text((bx + 22, by + 16), n, font=f(34), fill=c); d.text((bx + 22, by + 66), f'아래로 {tilt}도', font=f(54), fill='black')
    d.text((bx + 22, by + 144), f'좌우 방향 {yaw}도', font=f(30, 0), fill='black'); d.text((bx + 22, by + 192), f'화면 중앙 바닥 {1.5 / math.tan(math.radians(tilt)):.1f} m', font=f(30, 0), fill='black')
    d.multiline_text((bx + 22, by + 240), pos, font=f(32), fill=(200, 60, 0), spacing=10)
    a = math.radians(yaw); X2, Y2 = X + 62 * math.cos(a), Y - 62 * math.sin(a); d.line([(X, Y), (X2, Y2)], fill=c, width=8)
    d.polygon([(X2 + 22 * math.cos(a + k), Y2 - 22 * math.sin(a + k)) for k in (0, 2.3, -2.3)], fill=c)
d.text((o.width / 2, o.height - 45), '점선 = 웹캠 사이 거리   |   아래로 0도 = 수평   |   초록 2대 이상, 주황 1대, 빨강 발이 안 보임', font=f(30, 0), fill='black', anchor='mm')
o.save(D / '추천배치.png')
