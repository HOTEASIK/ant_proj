"""기존 설계도(로직 요약.drawio)와 만든 것을 나란히 비교하는 플로우차트. 같은 자료로 .drawio와 그림(html)을 만든다.
실행: python3 flowchart.py <저장할 폴더> <파일 이름> <그림용 html 폴더>
그림(png)은 html을 브라우저로 찍는다: firefox --headless --window-size <출력된 너비>,<높이> --screenshot <png> file://<html>"""
import html
import sys
from pathlib import Path

KIND = {'same': ('#4b5563', '#ffffff', '같음'), 'change': ('#1d4ed8', '#eff6ff', '바뀜'), 'add': ('#15803d', '#ecfdf5', '추가'), 'dummy': ('#c2410c', '#fff7ed', '더미·아직 없음'), 'orig': ('#0f766e', '#ffffff', '설계도')}
L, L2, R, R2, N = 60, 400, 860, 1200, 1570          # 왼쪽 큰 줄기, 왼쪽 갈림, 오른쪽 큰 줄기, 오른쪽 갈림, 다른 점
W, NW, TOP = 280, 470, 190
esc = lambda s: html.escape(s)


# 그림 한 쪽. node: 칸, edge: 화살표, note: 오른쪽의 "다른 점", row: 위에서 몇 번째 줄인지
class Page:
    def __init__(self, name, title, sub, step=150): self.name, self.title, self.sub, self.step, self.nodes, self.edges, self.notes, self.rows = name, title, sub, step, {}, [], [], 0

    def node(self, i, x, row, text, small='', kind='orig', shape='box', h=None):
        h = h or (120 if shape == 'q' else 92); self.rows = max(self.rows, row + 1)
        self.nodes[i] = dict(x=x, y=TOP + row * self.step + (120 - h) / 2, w=W, h=h, text=text, small=small, kind=kind, shape=shape)

    def edge(self, a, b, label='', out='b', into='t', via=(), at=None): self.edges.append((a, b, label, out, into, list(via), at))
    def note(self, row, text, kind): self.notes.append((TOP + row * self.step, text, kind))
    def pt(self, i, s): n = self.nodes[i]; return {'t': (n['x'] + n['w'] / 2, n['y']), 'b': (n['x'] + n['w'] / 2, n['y'] + n['h']), 'l': (n['x'], n['y'] + n['h'] / 2), 'r': (n['x'] + n['w'], n['y'] + n['h'] / 2)}[s]
    def y(self, row, d=60): return TOP + row * self.step + d

    # 화살표가 꺾이는 점들. via를 주면 그대로 쓰고, 없으면 한두 번 꺾어 잇는다
    def path(self, e):
        a, b, _, o, i, via, _ = e; p, q = self.pt(a, o), self.pt(b, i); pts = [p, *via]
        if not via and p[0] != q[0] and p[1] != q[1]: pts += [(q[0], p[1])] if o in 'lr' and i in 'tb' else [(p[0], q[1])] if o in 'tb' else [((p[0] + q[0]) / 2, p[1]), ((p[0] + q[0]) / 2, q[1])]
        return pts + [q]

    def label_at(self, e):
        if e[6]: return e[6]
        p = self.path(e); return (p[0][0] + (28 if e[3] == 'r' else -28 if e[3] == 'l' else 20 + 7 * len(e[2])), p[0][1] + (14 if e[3] == 'b' else -12))

    @property
    def size(self): return 2090, TOP + self.rows * self.step + 40


HEAD = [(30, 790, '기존 설계도', '로직 요약.drawio'), (830, 710, '만든 것', '2026-12-31 코드'), (1560, 500, '다른 점', '')]


# 여기서 만든 .drawio가 "2026-12-31_플로우차트_구역호출_설계비교.drawio"다. 그림을 고칠 때는 이 파일을 고치고 다시 만든다
def drawio(pages):
    out = ['<mxfile host="app.diagrams.net">']
    for k, p in enumerate(pages):
        w, h = p.size; c = []; box = lambda i, v, st, x, y, bw, bh: c.append(f'<mxCell id="{i}" value="{esc(v)}" style="{st}" vertex="1" parent="1"><mxGeometry x="{x}" y="{y}" width="{bw}" height="{bh}" as="geometry"/></mxCell>')
        plain = 'text;html=1;align=left;verticalAlign=middle;whiteSpace=wrap;fontColor=#1a1a1a;'
        box('ti', f'<b>{esc(p.title)}</b>', plain + 'fontSize=28;', 30, 14, 1500, 40); box('su', esc(p.sub), plain + 'fontSize=15;fontColor=#555555;', 30, 54, 1900, 28)
        for i, (x, bw, a, b) in enumerate(HEAD):
            box(f'la{i}', '', 'rounded=0;fillColor=#fafafa;strokeColor=#d1d5db;', x, 130, bw, h - 150); box(f'hd{i}', f'<b>{a}</b>' + (f' <font color="#666666" style="font-size:13px">{b}</font>' if b else ''), plain + 'fontSize=19;align=center;', x, 134, bw, 36)
        for i, (col, fill, name) in enumerate(KIND.values()): box(f'lg{i}', name, f'rounded=0;html=1;fontSize=14;fontColor={col};fillColor={fill};strokeColor={col};strokeWidth=2.5;', 30 + i * 160, 90, 150, 28)
        for i, n in p.nodes.items():
            col, fill, _ = KIND[n['kind']]; sh = {'box': 'rounded=0;', 'q': 'rhombus;spacing=2;', 'end': 'rounded=1;arcSize=50;'}[n['shape']]; fill = '#fff2cc' if n['shape'] == 'q' else '#e6e6e6' if n['shape'] == 'end' else fill
            v = f"<b>{esc(n['text']).replace(chr(10), '<br>')}</b>" + (f"<br><font style=\"font-size:12px\" color=\"#444444\">{esc(n['small']).replace(chr(10), '<br>')}</font>" if n['small'] else '')
            box(i, v, f"{sh}whiteSpace=wrap;html=1;fontSize=15;fontColor=#1a1a1a;fillColor={fill};strokeColor={col};strokeWidth=2.5;" + ('dashed=1;' if n['kind'] == 'dummy' else ''), n['x'], n['y'], n['w'], n['h'])
        for i, (y, t, kd) in enumerate(p.notes): box(f'nt{i}', f'<b><font color="{KIND[kd][0]}">[{KIND[kd][2]}]</font></b> ' + esc(t).replace('\n', '<br>'), plain + 'fontSize=14;', N, y, NW, 120)
        xy = {'t': (.5, 0), 'b': (.5, 1), 'l': (0, .5), 'r': (1, .5)}
        for i, e in enumerate(p.edges):
            (ox, oy), (ix, iy) = xy[e[3]], xy[e[4]]; pts = ''.join(f'<mxPoint x="{x}" y="{y}"/>' for x, y in p.path(e)[1:-1])
            c.append(f'<mxCell id="e{i}" style="edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;jumpStyle=arc;endArrow=block;endFill=1;strokeColor=#333333;strokeWidth=1.5;exitX={ox};exitY={oy};exitDx=0;exitDy=0;entryX={ix};entryY={iy};entryDx=0;entryDy=0;" edge="1" parent="1" source="{e[0]}" target="{e[1]}"><mxGeometry relative="1" as="geometry"><Array as="points">{pts}</Array></mxGeometry></mxCell>')
            if e[2]: lx, ly = p.label_at(e); lw = 14 * len(e[2]) + 8; box(f'el{i}', e[2], 'text;html=1;align=center;verticalAlign=middle;fontSize=13;fontColor=#1a1a1a;fillColor=#ffffff;', lx - lw / 2, ly - 9, lw, 18)
        out.append(f'<diagram id="p{k}" name="{p.name}"><mxGraphModel dx="1400" dy="900" grid="0" page="1" pageWidth="{w}" pageHeight="{h}" background="#ffffff"><root><mxCell id="0"/><mxCell id="1" parent="0"/>{"".join(c)}</root></mxGraphModel></diagram>')
    return '\n'.join(out + ['</mxfile>'])


def picture(p):
    """그림용 html. drawio와 같은 자리에 그린다."""
    w, h = p.size; div = lambda x, y, bw, bh, st, v: f'<div style="position:absolute;left:{x}px;top:{y}px;width:{bw}px;height:{bh}px;box-sizing:border-box;display:flex;align-items:center;{st}"><div style="width:100%">{v}</div></div>'; b = []; br = lambda s: esc(s).replace('\n', '<br>')
    b.append(div(30, 14, 1900, 40, 'font-size:28px;font-weight:700', esc(p.title)) + div(30, 54, 2000, 28, 'font-size:15px;color:#555', esc(p.sub)))
    for x, bw, a, s in HEAD: b.append(div(x, 130, bw, h - 150, 'background:#fafafa;border:1px solid #d1d5db', '') + div(x, 134, bw, 36, 'font-size:19px;text-align:center', f'<b>{a}</b> <span style="font-size:13px;color:#666">{s}</span>'))
    for i, (col, fill, name) in enumerate(KIND.values()): b.append(div(30 + i * 160, 90, 150, 28, f'font-size:14px;text-align:center;color:{col};background:{fill};border:2.5px {"dashed" if name.startswith("더미") else "solid"} {col}', name))
    s = [f'<svg style="position:absolute;left:0;top:0" width="{w}" height="{h}"><defs><marker id="a" markerWidth="9" markerHeight="8" refX="8" refY="4" orient="auto"><path d="M0,0L9,4L0,8z" fill="#333"/></marker></defs>']
    for n in p.nodes.values():
        if n['shape'] == 'q': x, y, a, c = n['x'], n['y'], n['w'], n['h']; s.append(f'<polygon points="{x + a / 2},{y} {x + a},{y + c / 2} {x + a / 2},{y + c} {x},{y + c / 2}" fill="#fff2cc" stroke="{KIND[n["kind"]][0]}" stroke-width="2.5" {"stroke-dasharray=6" if n["kind"] == "dummy" else ""}/>')
    for e in p.edges: s.append(f'<polyline points="{" ".join(f"{x},{y}" for x, y in p.path(e))}" fill="none" stroke="#333" stroke-width="1.5" marker-end="url(#a)"/>')
    b.append(''.join(s) + '</svg>')
    for n in p.nodes.values():
        col, fill, _ = KIND[n['kind']]; fill = '#e6e6e6' if n['shape'] == 'end' else fill; line = 'dashed' if n['kind'] == 'dummy' else 'solid'
        st = 'padding:0 44px;' if n['shape'] == 'q' else f'padding:0 8px;background:{fill};border:2.5px {line} {col};' + ('border-radius:46px;' if n['shape'] == 'end' else '')
        b.append(div(n['x'], n['y'], n['w'], n['h'], st + 'text-align:center;font-size:15px;line-height:1.25', f"<b>{br(n['text'])}</b>" + (f"<br><span style='font-size:12px;color:#444'>{br(n['small'])}</span>" if n['small'] else '')))
    for y, t, kd in p.notes: b.append(div(N, y, NW, 120, 'font-size:14px;line-height:1.4', f'<b style="color:{KIND[kd][0]}">[{KIND[kd][2]}]</b> {br(t)}'))
    for e in p.edges:
        if e[2]: x, y = p.label_at(e); lw = 14 * len(e[2]) + 8; b.append(div(x - lw / 2, y - 9, lw, 18, 'font-size:13px;text-align:center;background:#fff', esc(e[2])))
    return f'<!doctype html><meta charset="utf-8"><body style="margin:0;width:{w}px;height:{h}px;position:relative;background:#fff;color:#1a1a1a;font-family:\'Noto Sans CJK KR\',\'Noto Sans KR\',sans-serif;word-break:keep-all">{"".join(b)}</body>'


# 1쪽. 코드: zone_goal.py, mission.py, call_data.py
def delivery():
    p = Page('1. 호출부터 전달까지', '1. 호출부터 전달까지: 구역이 바뀌면 어떻게 하나', '왼쪽은 설계도의 C1-1, C2, C1-2, C1-3을 줄여 옮긴 것이다. 같은 높이에 있는 칸끼리 비교한다.'); n, e, t = p.node, p.edge, p.note
    n('a0', L, 0, '작업자가 구역을 골라 호출한다', 'mission/call'); n('b0', R, 0, '작업자가 구역을 골라 호출한다', 'mission/call, 더미 호출', 'dummy')
    t(0, '형식은 설계도와 비슷하지만 웹과 DB는 더미다. 칸 이름의 차이는 3쪽에 있다.', 'dummy')
    n('a1', L, 1, '할 수 있는 임무인가?', '', shape='q'); n('a1x', L2, 1, '거절 이유를 보여 준다'); n('b1', R, 1, '할 수 있는 임무인가?', '', 'change', 'q'); n('b1x', R2, 1, '거절 이유를 돌려준다', '', 'same')
    t(1, '작업자, 구역, 재고, 무게는 검사한다. 설계도에 있는 배터리와 경로 검사는 호출 때 하지 않는다. 배터리는 ant_solo의 drive가 출발 전에 확인하고, 실물용 live.py는 아직 확인하지 않는다.', 'change')
    n('b2', R, 2, '그 구역에 있던 사람을\n모두 후보로 기억한다', '누가 호출했는지 웹캠은 모르기 때문', 'add'); t(2, '설계도에는 없다. 호출한 순간의 사람을 기억해 두어야 구역을 옮겨도 따라갈 수 있다.', 'add')
    n('a3', L, 3, '적재 위치로 가서 싣는다', '적재 담당이 화면에서 확인'); n('b3', R, 3, '적재 위치로 가서 싣는다', '4초 더미, 실물용은 사람이 화면에서 확인.\n그동안에도 후보를 계속 추적', 'change')
    t(3, '설계도는 적재가 끝난 뒤 사람을 찾기 시작한다. 만든 것은 적재하는 동안에도 본다. 적재 담당의 화면은 아직 시험용이다.', 'change')
    n('a4', L, 4, '웹캠을 믿을 수 있는가?', '제때 옴, 위치 오차', shape='q'); n('a4x', L2, 5, '호출한 구역의\n정차 위치로 정한다', 'stop_x, stop_y, stop_yaw'); n('b4', R, 4, '웹캠이 연결돼 있는가?', '1초 안에 결과가 왔는지', 'change', 'q'); n('b4x', R2, 4, '마지막으로 정한\n구역을 유지한다', '코드 안에서만 CCTV_UNKNOWN', 'change')
    t(4, '끊기면 호출한 구역이 아니라 마지막으로 정한 구역으로 간다. 위치 오차 검사와, 끊긴 것을 mission/state로 알리는 일은 아직 없다. 녹화를 쓰는 시험에서는 끊기지 않는다. 실물용은 구역을 화면에서 고르는 것이 기본이다.', 'change')
    n('a5', L, 5, '호출한 구역에\n머무는 사람이 있는가?', 'person_stay_s 10초', shape='q'); n('b5', R, 5, '확인하지 않은\n후보가 있는가?', '', 'change', 'q'); n('b5x', R2, 5, '호출한 구역 → 새로 10초\n머문 사람의 구역 순서로 고른다', '갈 곳이 없으면 못 찾음으로 끝', 'change')
    t(5, '설계도는 호출한 구역에 사람이 있으면 누구든 그쪽으로 간다. 만든 것은 호출 때 있던 후보가 지금 어느 구역에 있는지를 본다.', 'change')
    n('a6x', L, 6, '다른 구역에\n머무는 사람이 있는가?', '', shape='q'); n('a7', L, 7, 'AMR과 가까운\n사람부터 고른다', 'max_candidates 3명'); n('b7', R, 7, '후보가 가장 많은 구역을 고른다', '같으면 가던 구역, 없으면 AMR과 가까운 쪽', 'change')
    t(7, '사람 한 명이 아니라 구역을 고른다. 다른 구역의 후보가 더 많을 때만 가던 곳을 바꾼다.', 'change')
    n('a8', L, 8, '사람 앞의 빈 곳을\n목표로 정한다', 'person_standoff_m'); n('b8', R, 8, '구역의 정차 위치를\n목표로 정한다', 'stop_x, stop_y, stop_yaw', 'change'); t(8, '"그 구역에만 도착하면 된다"는 사용자 결정에 따랐다. 사람 앞까지 가는 일은 인식 담당 b의 접근이 맡는다.', 'change')
    n('a9', L, 9, 'AMR을 보낸다', '사람이 goal_update_m(1 m)\n움직이면 목표를 갱신'); n('b9', R, 9, 'AMR을 보낸다', 'ant_solo의 drive 액션,\n실물용은 Nav2의 navigate_to_pose', 'same'); t(9, '설계도에도 주행 중 갱신이 있지만 값 이름만 적혀 있고 순서는 없다. 실물용은 출발 전에 LiDAR로 둘레 0.5 m를 보고, 물체가 있으면 어디인지 보여 주며 기다린다. 사람이 확인하면(출발) 0.25 m보다 먼 물체는 지나간다.', 'same')
    n('b10', R, 10, '가는 동안 후보의\n구역이 바뀌었는가?', '새 구역에서 2초', 'add', 'q'); n('b10x', R2, 10, '주행을 취소하고, 멈춘 것을\n확인한 뒤 새 구역으로', 'ZONE_MISMATCH', 'add'); t(10, '핵심 부분이다. drive는 달리는 중에 새 목표를 거절하므로 취소 → 결과 확인 → 새 목표 순서로 한다. 정지 잠금 중에는 새 목표를 보내지 않는다.', 'add')
    n('a11', L, 11, '도착했는가?', '', shape='q'); n('a11x', L2, 11, '짐을 적재 위치에 반납한다'); n('b11', R, 11, '도착했는가?', '', 'same', 'q'); n('b11x', R2, 11, '짐을 반납하고 돌아간다', '위치를 잃거나 갇히면 그 자리에 멈춤', 'same'); t(11, '실패하면 짐을 돌려놓는 것은 같다. 스스로 움직이면 안 되는 실패(LOST, ISOLATED)는 멈춘다. ISOLATED는 ant_solo에서만 나온다. 멈춘 뒤의 일은 4쪽의 "멈추고 사람을 부른다"와 같다.', 'same')
    n('a12', L, 12, '각반을 따라가\n표식을 확인한다', 'follow_and_verify, 담당 b'); n('b12', R, 12, '표식을 확인한다', '더미, 실물용은 사람이 답하거나\n--aruco로 인식에 넘김', 'dummy'); t(12, '실제 인식은 담당 b의 몫이다. 실물용은 도착하면 approach/request를 보내고 approach/result를 기다린다. 270초가 넘으면 취소하고, 취소의 답도 없으면 잠근 뒤 사람에게 묻는다. 이름은 b와 합의해야 한다.', 'dummy')
    n('a13', L, 13, '호출자인가?', '', shape='q'); n('a13x', L2, 13, '다음으로 가까운\n사람이 있는가?', '다른 번호면 바로 관제 알림', shape='q'); n('b13', R, 13, '호출자인가?', '', 'same', 'q'); n('b13x', R2, 13, '확인한 구역이\n3곳보다 적은가?', '', 'change', 'q')
    t(13, '설계도는 사람을 최대 3명, 만든 것은 구역을 최대 3곳 확인한다. 다른 번호(WRONG_MARKER)일 때 설계도는 바로 관제에 알리지만 만든 것은 남은 구역을 먼저 본다. 합의가 필요하다.', 'change')
    n('a14', L, 14, '도착을 기록한다', 'delivery_log, aruco_log'); n('a14x', L2, 14, '관제에 알리고 짐을 반납한다'); n('b14', R, 14, '도착을 기록한다', 'delivery_log만 (더미 DB)', 'dummy'); n('b14x', R2, 14, '실패를 남기고 짐을 반납한다', 'mission/state로 관제에 알림', 'same'); t(14, 'aruco_log 저장과 eta_at 채우기는 아직 없다.', 'dummy')
    n('a15', L, 15, '물건을 내리고 복귀한다', '범퍼 두 번 밀기 또는 화면 버튼', shape='end'); n('b15', R, 15, '물건을 내리고 복귀한다', '범퍼 두 번 밀기 또는 화면 버튼', 'same', 'end'); t(15, '자세한 순서는 4쪽에 있다.', 'same')
    # 왼쪽
    e('a0', 'a1'); e('a1', 'a1x', '아니오', 'r', 'l'); e('a1', 'a3', '예'); e('a3', 'a4'); e('a4', 'a5', '예'); e('a4', 'a4x', '아니오', 'r', 't'); e('a5', 'a6x', '아니오'); e('a5', 'a7', '예', 'l', 'l', [(44, p.y(5)), (44, p.y(7))], (50, p.y(5, 28)))
    e('a6x', 'a7', '예'); e('a6x', 'a4x', '아니오', 'r', 'b'); e('a7', 'a8'); e('a8', 'a9'); e('a4x', 'a9', '', 'r', 'r', [(730, p.y(5)), (730, p.y(9))]); e('a9', 'a11'); e('a11', 'a11x', '아니오', 'r', 'l'); e('a11', 'a12', '예'); e('a12', 'a13'); e('a13', 'a14', '예'); e('a13', 'a13x', '아니오', 'r', 'l')
    e('a13x', 'a14x', '아니오'); e('a13x', 'a8', '예', 'r', 'r', [(770, p.y(13)), (770, p.y(8))]); e('a14', 'a15')
    # 오른쪽
    e('b0', 'b1'); e('b1', 'b1x', '아니오', 'r', 'l'); e('b1', 'b2', '예'); e('b2', 'b3'); e('b3', 'b4'); e('b4', 'b4x', '아니오', 'r', 'l'); e('b4', 'b5', '예'); e('b5', 'b5x', '아니오', 'r', 'l'); e('b5', 'b7', '예'); e('b7', 'b8'); e('b8', 'b9'); e('b9', 'b10'); e('b10', 'b10x', '예', 'r', 'l'); e('b10', 'b11', '아니오')
    e('b4x', 'b8', '', 'r', 'r', [(1505, p.y(4)), (1505, p.y(8))]) ; e('b5x', 'b8', '', 'b', 'r', [(1340, p.y(8))])
    e('b10x', 'b7', '', 't', 'r', [(1340, p.y(9, 0)), (1180, p.y(9, 0)), (1180, p.y(7))])
    e('b11', 'b11x', '아니오', 'r', 'l'); e('b11', 'b12', '예'); e('b12', 'b13'); e('b13', 'b13x', '아니오', 'r', 'l'); e('b13', 'b14', '예'); e('b13x', 'b14x', '아니오'); e('b13x', 'b5', '예', 'r', 'l', [(1525, p.y(13)), (1525, p.y(13, -8)), (846, p.y(13, -8)), (846, p.y(5))]); e('b14', 'b15')
    return p


# 2쪽. 코드: ../person_tracker.py, people.py
def tracking():
    p = Page('2. 웹캠 작업자 추적', '2. 웹캠 작업자 추적: 가려져도 같은 사람을 이어 본다', '왼쪽은 설계도의 비전 인식 쪽, webcam_node.py. 만든 것은 시뮬레이션 녹화로 시험했다. 실물용 실시간 입력(zone_call/real)도 있지만 실제 웹캠으로는 써 보지 못했고 ROS 노드는 아니다.'); n, e, t = p.node, p.edge, p.note
    n('a0', L, 0, '웹캠 3대의 영상을 받는다', '1280×720, 5 Hz'); n('b0', R, 0, '웹캠 2대의 영상을 받는다', '1280×720, 10 Hz, 녹화 또는 실제 웹캠', 'change'); t(0, '2대는 웹캠 배치에서 정한 케이스 31이다. 5 Hz에서는 아직 시험하지 않았다.', 'change')
    n('a1', L, 1, '사람을 찾는다', 'YOLO26s'); n('b1', R, 1, '사람을 찾는다', 'YOLO26s', 'same'); t(1, '같은 모델을 쓴다.', 'same')
    n('a2', L, 2, '발 위치를 지도 좌표로 바꾼다', '호모그래피, 상자 아래 가운데'); n('b2', R, 2, '발 위치를 지도 좌표로 바꾼다', '카메라의 위치와 각도로 계산', 'change'); t(2, '시뮬레이션이라 카메라 값을 정확히 안다. 실물용은 webcam.py로 렌즈와 바닥 점을 보정해 쓴다. 실제 렌즈의 왜곡과 보정 오차는 시험하지 않았다.', 'change')
    n('b3', R, 3, '발이 제대로 보이는가?', '화면 밖, 자재, 다른 사람', 'add', 'q'); n('b3x', R2, 3, '방향만 쓰고\n거리는 그대로 둔다', '가려진 발은 더 멀리 보인다', 'add'); t(3, '설계도에도 "발이 가려지면 더 멀리 나옴"이라고 적혀 있지만 처리 방법은 없다.', 'add')
    n('b4', R, 4, '화면 아래로 잘렸던\n발이 돌아왔는가?', '상자가 이어지고 옷도 맞음', 'add', 'q'); n('b4x', R2, 4, '같은 사람으로 보고\n위치를 새로 잡는다', 'follow_14 수정', 'add'); t(4, '2차 평가에서 작업자를 새 사람으로 잘못 등록한 문제를 고친 것이다.', 'add')
    n('a5', L, 5, '모든 웹캠의 사람을\n지도에서 합쳐 추적한다', 'ByteTrack 방식'); n('b5', R, 5, '모든 웹캠의 사람을\n지도에서 합쳐 추적한다', '위치 + 옷 색 + 상자 이어짐', 'change'); t(5, '지도에서 추적기 하나로 합치는 것은 같다. 옷 색을 함께 보고, 다른 사람의 상자는 빼앗지 않게 했다.', 'change')
    n('a6', L, 6, '작업자가 보이는가?', '', shape='q'); n('a6x', L2, 6, '위치를 갱신한다', 'VISIBLE'); n('b6', R, 6, '작업자가 보이는가?', '0.3초까지는 보이는 것으로 침', 'same', 'q'); n('b6x', R2, 6, '위치를 갱신한다', 'VISIBLE', 'same'); t(6, '상태 이름 세 가지(VISIBLE, OCCLUDED, UNSURE)는 같다.', 'same')
    n('b7', R, 7, '닮은 사람과 붙은\n채로 놓쳤는가?', '같은 옷, 0.6 m 안', 'add', 'q'); t(7, '설계도에는 없다. 누가 작업자인지 알 수 없으므로 10초를 기다리지 않고 바로 확인을 요청한다.', 'add')
    n('a9', L, 8, '방금 가려졌는가?', 'person_occluded_s', shape='q'); n('a9x', L2, 8, '마지막 위치를 유지한다', 'OCCLUDED'); n('b8', R, 8, '가려진 지\n10초가 지났는가?', 'person_occluded_s', 'same', 'q'); t(8, '시간은 같다. 만든 것은 10초를 먼저 보고, 그 안에서만 다시 나타난 사람을 찾는다.', 'same')
    n('b9', R, 9, '같은 옷의 사람이\n다시 나타났는가?', '걸어갈 수 있는 거리 안', 'add', 'q'); n('b9x', R2, 9, '닮은 다른 사람일\n수도 있는가?', '계속 따로 보이던 사람은 뺀다', 'add', 'q'); t(9, '설계도에는 다시 찾는 순서가 없다. "계속 보이던 사람은 후보에서 뺀다"는 low-decoy 수정이다.', 'add')
    n('b10', R, 10, '마지막 위치를 유지한다', 'OCCLUDED', 'same'); n('b10x', R2, 10, '다시 이어 본다', 'VISIBLE', 'add'); t(10, 'OCCLUDED일 때 마지막 위치를 유지하는 것은 같다.', 'same')
    n('a10', L, 11, '확인이 필요하다고 알린다', 'UNSURE. AMR이 표식으로 확인', shape='end'); n('b11x', R2, 11, '확인이 필요하다고 표시한다', 'UNSURE. 표식 확인은 더미', 'dummy', 'end'); t(11, '확실하지 않으면 위치를 내지 않는 것은 같다. 한 번 UNSURE가 되면 표식 확인 전에는 스스로 풀지 않는다. 표식 확인과 관제 화면 연결은 아직 없다.', 'dummy')
    e('a0', 'a1'); e('a1', 'a2'); e('a2', 'a5'); e('a5', 'a6'); e('a6', 'a6x', '예', 'r', 'l'); e('a6', 'a9', '아니오'); e('a9', 'a9x', '예', 'r', 'l'); e('a9', 'a10', '아니오')
    e('b0', 'b1'); e('b1', 'b2'); e('b2', 'b3'); e('b3', 'b3x', '아니오', 'r', 'l'); e('b3', 'b4', '예'); e('b4', 'b4x', '예', 'r', 'l'); e('b4', 'b5', '아니오'); e('b4x', 'b5', '', 'b', 'r'); e('b3x', 'b5', '', 'r', 'r', [(1505, p.y(3)), (1505, p.y(5))]); e('b5', 'b6'); e('b6', 'b6x', '예', 'r', 'l')
    for i in ('b7', 'b8', 'b9x'): e(i, 'b11x', '예', 'r', 'r', [(1505, p.y(int(i[1]))), (1505, p.y(11))], (1490, p.y(9, 44)) if i == 'b9x' else None)
    e('b6', 'b7', '아니오'); e('b7', 'b8', '아니오'); e('b8', 'b9', '아니오'); e('b9', 'b9x', '예', 'r', 'l'); e('b9', 'b10', '아니오'); e('b9x', 'b10x', '아니오')
    return p


# 3쪽. 코드: call_data.py, mission_node.py
def data():
    p = Page('3. 주고받는 값', '3. 주고받는 값: 설계도와 맞춰야 할 곳', '선으로 잇는 순서가 아니라 줄마다 같은 값을 비교한 표다.', 112); n, t = p.node, p.note
    rows = [('호출 번호\nrequest_id', '호출마다 새 UUID', '고정 글자', 'dummy', 'UUID로 바꾼다. 시험이 끝난 뒤 고칠 것.'),
            ('배송할 구역\ndest_zone', 'CallRobot.srv의 dest_zone [제안]', 'CallRobot.srv의 zone_id', 'change', '이름만 다르고 뜻은 같다. 공용 ant_interfaces의 zone_id를 그대로 쓴다 (사용자 결정, 2026-12-31).'),
            ('실을 물건\nitems', '여러 종류 ItemQuantity[]', '한 종류만 받음', 'change', '두 종류 이상이면 WRONG_ITEM으로 거절한다. DB의 delivery_log가 자재 한 칸이라 그렇게 했다.'),
            ('구역 자료\nzone_list', 'name, 정차 위치', 'name, 정차 위치 + 경계 x_min~y_max', 'add', '구역 경계가 없으면 사람이 어느 구역에 있는지 알 수 없다. DB 담당 f와 합의해야 한다. 웹의 실제 자료는 x1, y1, x2, y2, area_yaw로 온다. 실물용은 그 중점을 정차 위치로, 두 모서리를 웹캠용 경계로 쓴다. DB의 최신 맵과 지금 모드의 구역만 받는다.'),
            ('시각\nrequested_at 등', 'date', '숫자(초)', 'dummy', 'date로 바꾼다. 실물용의 숫자는 PC가 켜진 때부터 잰 초다.'), ('예상 도착 시각\neta_at', '경로로 계산해 저장', '비어 있음', 'dummy', '계산해서 채운다.'), ('표식 기록\naruco_log', '성공, 실패를 모두 저장', '없음', 'dummy', '저장을 더한다. 표식 값은 b의 결과를 받아야 한다.'),
            ('표식 확인 요청과 결과\napproach/request, result', 'follow_and_verify 액션', 'String에 JSON', 'change', '사용자 지정 형식을 라즈베리 파이와의 통신에 넣지 않으려고 표준 형식을 쓴다. 이유의 이름은 follow_and_verify와 같다. b와 합의해야 한다.'),
            ('구역별 사람\ncctv/zone_people', '5 Hz, stay_s와 상태', '1 Hz, 위치만', 'change', '가제보 시험용 mission_node.py만 보낸다. 임무 단계가 바뀔 때도 보낸다. 주기, 머문 시간, 끊김 상태를 맞춰야 한다.'),
            ('임무 상태\nmission/state', 'MissionState', 'MissionState', 'same', '단계, 상태, 이유의 이름을 설계도대로 쓴다. 예상 시간은 범퍼로 확인한 뒤 출발을 기다리는 5초 동안만 채우고, 그 밖에는 -1이다. 실물용은 보내지 않고 시험용 화면과 기록 파일에만 남긴다.'), ('속도 명령\ncmd_vel', '정지 잠금만 보냄', '정지 잠금만 보냄', 'same', '임무 노드는 속도를 보내지 않는다. 라즈베리 파이와의 통신에도 새 형식을 더하지 않았다.')]
    for i, (name, a, b, k, why) in enumerate(rows): n(f'k{i}', L, i, name, h=80); n(f'a{i}', L2, i, a, h=80); n(f'b{i}', R + 175, i, b, '', k, h=80); t(i, why, k)
    return p


# 4쪽. 코드: receipt.py, mission.py의 handover, fail, home
def unload():
    p = Page('4. 물건 내림 확인과 복귀', '4. 물건 내림 확인과 복귀: 발로 두 번 밀거나 화면 버튼을 누른다', '왼쪽은 설계도의 C1-3을 옮긴 것이다. 만든 것은 같은 순서를 따르고, 멈춘 뒤의 처리만 시험용으로 줄였다. 가짜 로봇과 가제보에서 확인했고 실물에서는 아직 확인하지 않았다.', 140); n, e, t = p.node, p.edge, p.note
    for k, (x, x2) in (('a', (L, L2)), ('b', (R, R2))):
        kd = lambda v='same': 'orig' if k == 'a' else v; my = k == 'b'
        n(k + '0', x, 0, '범퍼 반사 동작을 끄고\n범퍼 값을 잠시 무시한다', 'bump_settle_s 2초', kd()); n(k + '1', x, 1, '앞 범퍼 3곳의\n눌림 값을 읽는다', 'hazard_detection', kd()); n(k + '1x', x2, 1, "작업자가 화면에서\n'모두 내렸습니다'를 누른다", 'mission/confirm_receipt', kd('dummy'))
        n(k + '2', x, 2, '앞 범퍼를 짧게\n두 번 밀었는가?', '1초 이하. 또는 모션 신호' if my else '1초 이하, 간격 0.15~2초', kd(), 'q'); n(k + '2x', x2, 2, '화면에서 내림을\n확인했는가?', '예면 5초 없이 바로 출발' if my else '', kd(), 'q')
        n(k + '3', x, 3, '곧 출발한다고 알린다', '알림음, depart_wait_s 5초' if my else '화면과 알림음, depart_wait_s 5초', kd('change')); n(k + '3x', x2, 3, '3분이 지났는가?', 'receipt_timeout_s', kd(), 'q')
        n(k + '4', x, 4, '작업자가 출발을\n보류했는가?', '다시 밀거나 버튼', kd(), 'q'); n(k + '4x', x2, 4, '출발을 보류하고\n3분을 다시 잰다', 'UNLOAD_HELD', kd())
        n(k + '5', x, 5, '전달 완료와 확인 방법을\n기록한다', 'RECEIVED_BUMPER, _MOTION, RECEIVED' if my else 'RECEIVED_BUMPER, RECEIVED', kd('dummy')); n(k + '6x', x2, 6, '관제에 내림 확인이\n없다고 알린다', 'NO_RECEIPT', kd()); n(k + '7x', x2, 7, '짐을 적재 위치로\n되가져간다', '', kd())
        n(k + '8x', x2, 8, "적재 담당이 '짐 내림 완료'를\n누른다", 'mission/confirm_unload', kd('dummy')); n(k + '9', x, 9, '충전 위치로 간다', '출발할 때 반사 동작을 다시 켬', kd())
        n(k + '10', x, 10, '도착했는가?', '', kd(), 'q'); n(k + '10x', x2, 10, '멈추고 사람을 부른다', 'STOPPED. 임무는 여기서 끝남' if my else '', kd('change')); n(k + '11', x, 11, '충전독에 넣는다', 'solo/dock, 실물용은 --dock일 때만' if my else '공통 3', kd()); n(k + '12', x, 12, '충전독에 붙었는가?', '', kd(), 'q'); n(k + '13', x, 13, '임무를 끝내고\n다음 호출을 기다린다', '', kd(), 'end')
        up, r1, r2 = x + 322, x + 644, x + 672
        e(k + '0', k + '1'); e(k + '1', k + '2'); e(k + '1x', k + '2x'); e(k + '2', k + '2x', '아니오', 'r', 'l', (), (x + 296, p.y(2, 46))); e(k + '2', k + '3', '예'); e(k + '3', k + '4'); e(k + '4', k + '4x', '예', 'r', 'l', (), (x + 296, p.y(4, 46))); e(k + '4', k + '5', '아니오')
        e(k + '2x', k + '3x', '아니오'); e(k + '2x', k + '5', '예', 'r', 'r', [(r2, p.y(2)), (r2, p.y(5))]); e(k + '3x', k + '1', '아니오', 'l', 'r', [(up, p.y(3)), (up, p.y(1))], (x + 316, p.y(3, 74))); e(k + '3x', k + '6x', '예', 'r', 'r', [(r1, p.y(3)), (r1, p.y(6))])
        e(k + '4x', k + '1', '', 'b', 'r', [(x2 + W / 2, p.y(4, 122)), (up, p.y(4, 122)), (up, p.y(1))]); e(k + '5', k + '9'); e(k + '6x', k + '7x'); e(k + '7x', k + '8x'); e(k + '8x', k + '9', '', 'b', 'r', [(x2 + W / 2, p.y(9))])
        e(k + '9', k + '10'); e(k + '10', k + '10x', '아니오', 'r', 'l'); e(k + '10', k + '11', '예'); e(k + '11', k + '12'); e(k + '12', k + '10x', '아니오', 'r', 'b'); e(k + '12', k + '13', '예')
    t(0, '물건을 내리는 사람 앞에서 로봇이 스스로 물러나면 안 되기 때문이다. 끄는 요청은 넣었지만 시뮬레이션의 기체는 거절했다. robot4에서는 이 기능이 PC에 보이지 않아 아직 끌 수 없다.', 'same'); t(1, '화면의 버튼을 받는 서비스는 만들었다. 웹 화면은 담당 f의 일이라 시험용 화면과 터미널을 쓴다. 다른 작업자의 버튼은 거절한다. robot4의 범퍼 신호는 아직 PC로 오지 않아 실물은 버튼이나 모션으로 확인한다.', 'dummy')
    t(2, '한 번 닿은 것, 1초 넘게 기댄 것, 옆에서 부딪힌 것은 세지 않는다. 규칙은 prototype/bump.py를 그대로 쓴다. 모션 신호(receipt/motion)도 5초 뒤 출발한다. 모션을 알아보는 프로그램은 아직 없다. 화면 버튼은 5초를 기다리지 않으므로 누른 뒤에는 보류할 수 없다.', 'same'); t(3, '알림음은 낸다. 남은 시간은 mission/state의 eta_s로 보내고, 화면 표시는 웹이 해야 한다.', 'change')
    t(4, '급하게 세 번 민 것(1초 안)은 보류로 보지 않는다. 범퍼가 눌려 있는 동안에는 출발하지 않는다.', 'same'); t(5, '더미 DB에 쓴다. 확인 방법은 설계도대로 DB가 아니라 mission/state의 reason으로 알린다.', 'dummy')
    t(7, '배송은 실패로 남긴다. 반납 길이 막히면 되풀이하지 않고 사람을 부른다.', 'same'); t(8, '짐이 비었는지 AMR은 모른다. 누를 때까지 적재 위치에서 기다린다. 화면은 1번 줄과 같이 웹이 만들어야 한다.', 'dummy')
    t(9, '이동과 도킹은 단독 주행 코드(src/ant_solo)를 그대로 쓴다. 실물용은 Nav2로 가고, --dock이 없으면 대기 위치에 서는 것으로 끝난다.', 'same'); t(10, '시험용이라 멈춘 뒤의 잠금은 없다. 짐이 남아 있어도 새 호출을 받으므로 사람이 먼저 확인해야 한다. 실물에서 위치를 잃거나 취소의 답이 없으면 정지 잠금이 걸려, 재개 전에는 받지 않는다.', 'change'); t(13, '설계도는 completed_at을 두 곳에서 쓴다. 만든 것은 전달했으면 내림을 확인한 때, 못 했으면 돌아와서 끝난 때를 적는다. 작업자에게 가거나 짐을 반납하다가 멈춰서 끝나면 비어 있다.', 'change')
    return p


# 5쪽. 코드: corners.py, mission.py의 around(). ArUco가 하는 일은 넘기기만 한다
def corners():
    p = Page('5. 중점에 물체가 있을 때', '5. 중점에 물체가 있을 때: 삼각형의 꼭짓점에서 찾는다', '1쪽의 "AMR을 보낸다"와 "표식을 확인한다" 사이에 들어간다. 설계도에는 없는 순서다.'); n, e, t = p.node, p.edge, p.note
    n('a0', L, 0, '구역의 정차 위치로 간다', 'stop_x, stop_y, stop_yaw'); n('b0', R, 0, '구역의 중점으로 간다', '', 'same')
    n('b1', R, 1, '중점에 물체가 있는가?', '2.5 m 안에서 LiDAR로 0.6초', 'add', 'q'); n('b1x', R2, 1, '중점에서 표식을 확인한다', '1쪽과 같음', 'same'); t(1, '중점 0.5 m 안에 지도에 없는 물체가 이어서 보이면 막힌 것으로 본다. 지나가는 사람은 거른다.', 'add')
    n('b2', R, 2, '물체를 감싸는 삼각형을 그린다', '꼭짓점 = 중점에서 2r', 'add'); t(2, 'r은 중점에서 물체 끝까지. 작은 물체는 꼭짓점이 너무 가까워지므로 r + 0.65 m보다 가깝게 두지 않는다. 방향은 구역 안에 들어가게 고른다.', 'add')
    n('b3', R, 3, '다음 꼭짓점으로 간다', '추적한 후보에 가까운 곳부터', 'add'); t(3, '가는 길과 속도는 기존 Nav2와 MPPI가 정한다. MPPI 값은 바꾸지 않았다. 좁은 틈 앞에서 5초 제자리면 틈 너머 0.7 m의 점을 먼저 목표로 준다(징검다리). 25초 동안 못 나아가면 다음 꼭짓점으로 간다.', 'add'); n('b4', R, 4, '꼭짓점에도 물체가 있는가?', '', 'add', 'q'); n('b4x', R2, 4, '그 꼭짓점만 바깥으로 늘린다', '구역을 벗어나면 건너뛴다', 'add'); n('b3x', R2, 3, '두 물체 사이의\n경유점을 지난다', '늘린 곳으로 10초 못 나아갈 때 한 번', 'add'); t(4, '물체를 지나 0.65 m 떨어질 때까지 늘린다. 막히지 않으면 바로 간다. 10초 막히면 중점의 물체와 꼭짓점의 물체 사이 가운데를 먼저 지난다(경유점). 실제 구역은 폭이 약 2.5 m라 늘릴 자리가 거의 없어 건너뛰게 된다. [계산]', 'add')
    n('b5', R, 5, 'ArUco에 넘긴다', '그 자리에서 360도 돌며 찾기는 담당 b', 'dummy'); t(5, '요청에 "spot", "spots", "spin": true를 더한다. b와 합의해야 한다.', 'dummy')
    n('b6', R, 6, '호출자를 찾았는가?', '', 'add', 'q'); n('b6x', R2, 6, '물건을 내리고 복귀한다', '4쪽', 'same'); n('b7', R, 7, '남은 꼭짓점이 있는가?', '', 'add', 'q')
    n('b8', R, 8, '다음 구역으로 간다', '갈 곳이 없으면 짐을 되가져간다', 'same'); t(8, '한 곳도 보지 못했으면 호출자가 없는 것(NO_MARKER)이 아니라 ZONE_BLOCKED로 남긴다.', 'add')
    e('b0', 'b1'); e('b1', 'b1x', '아니오', 'r', 'l'); e('b1', 'b2', '예'); e('b2', 'b3'); e('b3', 'b4'); e('b4', 'b4x', '예', 'r', 'l'); e('b4x', 'b3x', '못 감', 't', 'b'); e('b3x', 'b3', '', 'l', 'r'); e('b4', 'b5', '아니오'); e('b5', 'b6'); e('b6', 'b6x', '예', 'r', 'l'); e('b6', 'b7', '아니오'); e('b7', 'b3', '예', 'l', 'l', [(R - 18, p.y(7)), (R - 18, p.y(3))]); e('b7', 'b8', '아니오')
    return p


if __name__ == '__main__':
    out, name = Path(sys.argv[1]), sys.argv[2]; pages = [delivery(), tracking(), data(), unload(), corners()]; (out / f'{name}.drawio').write_text(drawio(pages))
    pic = Path(sys.argv[3]); pic.mkdir(exist_ok=True)
    for i, p in enumerate(pages, 1): (pic / f'{i}.html').write_text(picture(p)); print(i, *map(int, p.size))
