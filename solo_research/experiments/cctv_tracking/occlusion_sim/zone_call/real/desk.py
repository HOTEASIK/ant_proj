"""화면의 버튼과 임무 순서(mission.py)를 잇는다. ROS를 쓰지 않는다. 웹 담당(f)의 화면이 나오기 전까지 쓰는 시험용이다."""
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from call_data import accept, find, post_mission
from mission import Mission
from zone_goal import SEEN, ZoneGoal

# 시험용 호출은 늘 같은 작업자와 자재다. 작업자를 확인하지 않는다
WORKER, ITEM = 101, 'BOLT-M12'


class ManualPeople:
    """웹캠 대신 사람이 화면에서 작업자가 있는 구역을 고른다."""
    manual = True

    def __init__(self, zones): self.box, self.zone = {z.name: z.box for z in zones}, None
    def _at(self): b = self.box[self.zone]; return (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
    def call(self, t, zone, goal): self.zone = zone; goal.call(t, zone, {1: self._at()})
    def seen(self): return {1: (self._at(), SEEN)}
    def info(self): return f'화면에서 고름: {self.zone}' if self.zone else ''


class Desk:
    def __init__(self, db, zones, nav, people, home, dock, approach=None):
        self.approach = approach                               # ArUco 인식에 넘기는 곳. 없으면 사람이 화면에서 답한다
        self.db, self.zones, self.nav, self.people, self.home, self.dock = db, zones, nav, people, home, dock
        self.lock, self.m, self.job, self.loaded, self.marker, self.last, self.want_resume, self.message = threading.RLock(), None, None, False, None, '', False, ''; self.only_bench = False; self.corners = None        # 중점에 물체가 있을 때 쓴다. live.py가 넣는다

    def stop(self): raise NotImplementedError                # live.py가 넣는다

    # [플로우차트 1쪽] "할 수 있는 임무인가?" → "후보로 기억한다". 임무 하나를 만든다. 움직임은 run()이나 bench()가 정한다
    def _new(self, zone):
        a = accept(self.db, post_mission(self.db, WORKER, ITEM, 1, zone), self.nav.now())
        if not a['accepted']: return a['reason']
        if self.approach: self.approach.reset()
        if self.corners: self.corners.clear()
        g = ZoneGoal(self.zones); self.people.call(self.nav.now(), zone, g); self.loaded, self.marker, self.last = False, None, ''
        self.m = Mission(self.db, a['mission_id'], 'robot4', self.nav, g, self.people.seen, self._verify, loaded=lambda: self.loaded, home=self.home, dock=self.dock, corners=self.corners); return ''

    # ArUco 인식을 쓰면 사람은 그쪽이 답하지 못할 때만 답한다
    def _by_hand(self): return not self.approach or self.approach.failed

    # [플로우차트 1쪽] "표식을 확인한다"와 "호출자인가?". approach가 있으면 그 결과를, 없으면 사람의 답을 쓴다. 사람의 답은 한 번 읽으면 지워, 앞 구역의 답이 다음 구역에 쓰이지 않게 한다
    def _verify(self, zone):
        if not self._by_hand(): return self.approach.step(self.nav.now(), self.nav.locked is not False, self.m.d['_id'], int(self.m.d['marker_id']), zone, self.m.spot)
        out, self.marker = self.marker, None; return out

    def bench(self):
        """제자리에서 내림 확인만 해 본다. 주행 목표를 만들지 않는다."""
        self.only_bench = True; why = self._new(self.zones[0].name); assert not why, why
        def job(): self.last = yield from self.m.handover(); self.m.set('', 'IDLE')
        self.job = job()

    def do(self, what, arg=None):
        """버튼 하나. 받으면 '', 거절하면 이유"""
        if what == 'stop': self.stop(); return ''              # 잠금(self.lock)을 기다리지 않는다
        if what == 'resume':
            if self.only_bench: return 'WRONG_PHASE'
            self.want_resume = True; return ''
        with self.lock:
            zones = [z.name for z in self.zones]
            # 주의: job이 없으면 앞 임무가 STOPPED로 끝나 짐이 남아 있어도 새 호출을 받는다. 시험용이라 그대로 둔다 ([플로우차트 4쪽] "멈추고 사람을 부른다")
            if what == 'call':
                if self.job: return 'WRONG_PHASE'
                if self.nav.locked is not False: return 'STOP_CMD'
                if arg not in zones: return 'NOT_FOUND'
                why = self._new(arg); self.job = None if why else self.m.run(); return why
            if not self.job: return 'NOT_FOUND'
            if what == 'moved':
                if not self.people.manual or arg not in zones: return 'NOT_FOUND'
                self.people.zone = arg; return ''
            if what == 'go': return self.nav.go_anyway()
            i, who = self.m.d['_id'], self.m.requester
            # [플로우차트 4쪽]의 버튼 세 가지
            if what == 'receipt': return self.m.confirm_receipt(i, who)
            if what == 'motion': return self.m.confirm_motion(i)
            if what == 'hold': return self.m.hold_departure(i, who)
            if what == 'unload': return self.m.confirm_unload(i, 'LOADER')
            if what == 'loaded' and self.m.phase == 'LOADING': self.loaded = True; return ''
            if what == 'marker' and self.m.phase == 'APPROACH' and self._by_hand() and arg in ('ok', 'none'): self.marker = 'ARRIVED' if arg == 'ok' else 'NO_MARKER'; return ''
            return 'WRONG_PHASE'

    def step(self):
        with self.lock:
            if not self.job: return
            try: next(self.job)
            except StopIteration:
                self.job = None; d = self.m.d
                if not self.last: self.last = d['status'] + (f" ({d['fail_reason']})" if d['fail_reason'] else '')

    def bump(self, t, pressed):
        with self.lock:
            if self.job: self.m.bump(t, pressed)

    # 지금 누를 수 있는 버튼의 이름
    def _can(self):
        if not self.job: return ['call']
        m = self.m; out = {'LOADING': ['loaded'], 'APPROACH': ['marker'] if self._by_hand() else [], 'UNLOADING': ['unload'], 'HANDOVER': ['receipt'] + (['hold'] if m.receipt and m.receipt.leaving else [])}.get(m.phase, [])
        return out + (['moved'] if self.people.manual and m.phase in ('TO_LOAD', 'LOADING', 'TO_WORKER', 'APPROACH') else []) + (['go'] if self.nav.note == 'OBSTACLE' else [])

    def state(self):
        m = self.m; left = m.receipt.left(self.nav.now()) if m and m.receipt else None
        return dict(zones=[z.name for z in self.zones], phase=m.phase if m else '', state=m.state if m else 'IDLE', reason=m.reason if m else '', going=m.choice.zone if m and m.choice else '', cargo=bool(m and m.cargo), can=self._can(), locked=self.nav.locked is not False, bench=self.only_bench,
                    left=None if left is None else round(left, 1), last=self.last, note=self.nav.note, near=getattr(self.nav, 'near', ''), message=self.message, people=self.people.info(), corners=self.corners.info() if self.corners else [], order=self.corners.order if self.corners else [], log=[list(k) for k in m.log[-8:]] if m else [])


WORDS = {'실음': ('loaded', None), '맞음': ('marker', 'ok'), '없음': ('marker', 'none'), '내림': ('receipt', None), '보류': ('hold', None), '회수': ('unload', None), '출발': ('go', None)}      # 터미널에 치는 말. 화면의 버튼과 같다
# "내림"은 5초를 기다리지 않는다. 둘레가 비어 있으면 바로 출발한다 ([플로우차트 4쪽] "화면에서 내림을 확인했는가?"의 예). 5초는 범퍼로 확인했을 때만이다
HELP = dict(loaded='실음 (누르면 출발)', marker='맞음 / 없음 (호출한 작업자가 있는지)', receipt='내림 (다 내렸음, 바로 출발)', hold='보류 (아직 내리는 중)', unload='회수 (되가져온 짐을 내림, 출발)', go='★ 출발 (막는 것이 사람이 아니고 닿지 않는 것을 눈으로 확인했음)')
PHASE = {'': '대기 중', 'TO_LOAD': '적재 위치로 가는 중', 'LOADING': '싣는 중', 'TO_WORKER': '작업자에게 가는 중', 'APPROACH': '호출자 확인', 'HANDOVER': '물건 내리는 중', 'TO_RETURN': '짐을 되가져가는 중', 'UNLOADING': '되가져온 짐 내리는 중', 'TO_DOCK': '돌아가는 중'}


def menu(s):
    """지금 상태와, 터미널에 칠 수 있는 말 한 줄"""
    z = ' '.join(f'{i}={n}' for i, n in enumerate(s['zones'], 1)); can = [f"{'호출' if c == 'call' else '작업자가 옮긴 구역'} {z}" if c in ('call', 'moved') else HELP[c] for c in s['can']]
    head = PHASE.get(s['phase'], s['phase']) + (f" [{s['going']}]" if s['phase'] and s['going'] else '') + (f" ({s['last']})" if not s['phase'] and s['last'] else ''); why = ' '.join(k for k in (s['reason'], s['note'], s['near'] if s['note'] else '', s['message']) if k)
    return f"{head}{' · ' + why if why else ''}\n   " + ('★ 잠김. 재개 (바로 움직임) | ' if s['locked'] else '') + ' | '.join(can + ['엔터=정지'])


def typed(desk, line):
    """터미널에 친 한 줄. 받으면 '', 아니면 까닭. 그냥 엔터는 정지다."""
    w = line.strip()
    if w in ('', '정지'): return desk.do('stop')
    if w == '재개': why = desk.do('resume')
    elif w in WORDS: why = desk.do(*WORDS[w])
    else:
        names = [z.name for z in desk.zones]; zone = names[int(w) - 1] if w.isdecimal() and 0 < int(w) <= len(names) else w
        if zone not in names: return f'모르는 말: {w}'
        can = desk.state()['can']; why = desk.do('call' if 'call' in can else 'moved', zone) if {'call', 'moved'} & set(can) else 'WRONG_PHASE'
    return {'': '', 'WRONG_PHASE': '지금은 할 수 없음', 'NOT_FOUND': '진행 중인 배송이 없음', 'STOP_CMD': '잠겨 있음. 먼저 재개', 'TOO_CLOSE': '물체가 너무 가까움. 치우거나 로봇을 옮길 것'}.get(why, why)


# 시험용 화면. 주소의 열쇠(k)가 맞을 때만 답한다
def serve(desk, key, host, port):
    page = (Path(__file__).parent / 'page.html').read_bytes()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *_): pass

        def _send(self, body, kind='application/json', code=200):
            self.send_response(code); self.send_header('Content-Type', kind + '; charset=utf-8'); self.send_header('Content-Length', str(len(body))); self.send_header('Cache-Control', 'no-store'); self.send_header('Referrer-Policy', 'no-referrer'); self.end_headers(); self.wfile.write(body)

        def _bad(self):
            u = urlparse(self.path); self.where = u.path
            if parse_qs(u.query).get('k') == [key]: return False
            self._send(b'{}', code=403); return True

        def do_GET(self):
            if self._bad(): return
            if self.where == '/': self._send(page, 'text/html')
            elif self.where == '/state': self._send(json.dumps(desk.state(), ensure_ascii=False).encode())
            else: self._send(b'{}', code=404)

        def do_POST(self):
            if self._bad(): return
            try: q = json.loads(self.rfile.read(min(int(self.headers.get('Content-Length', 0)), 4096))); why = desk.do(q['what'], q.get('arg'))
            except (ValueError, KeyError, TypeError): self._send(b'{}', code=400); return
            self._send(json.dumps(dict(why=why)).encode())
    s = ThreadingHTTPServer((host, port), H); s.daemon_threads = True; threading.Thread(target=s.serve_forever, daemon=True).start(); return s
