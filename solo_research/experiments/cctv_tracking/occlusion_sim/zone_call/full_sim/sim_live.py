#!/usr/bin/env python3
"""real/live.py를 그대로 돌리면서, 웹캠만 가제보로 바꾸고 지금 상태를 영상(video.py)과 RViz에 보낸다. 사용: sim_live.py <폴더> <live.py의 인자들>"""
import json
import os
import socket
import sys
import threading
import time
from pathlib import Path

if os.environ.get('ROS_DOMAIN_ID') != '79': sys.exit('도메인 79가 아님. run.sh로 실행')
HERE = Path(__file__).resolve().parent; sys.path[:0] = [str(HERE.parent / 'real'), str(HERE.parent)]
import campeople  # noqa: E402
import live  # noqa: E402
from geometry_msgs.msg import Point  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

OUT = Path(sys.argv.pop(1)).resolve(); UDP = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); PORT = 47790
send = lambda **k: UDP.sendto(json.dumps(k, ensure_ascii=False).encode(), ('127.0.0.1', PORT))  # noqa: E731
live.mppi.BAGS = str(OUT / 'rosbag'); live.mppi.TOPICS = [*live.mppi.TOPICS, 'sim/markers', 'sim_ground_truth_pose', 'robot_description']; campeople.WEBCAM, campeople.PY = HERE / 'sim_webcam.py', str(HERE / 'gzpy.sh'); Base = campeople.CamPeople


class SimCam(Base):
    def __init__(self, folder): super().__init__(OUT / '보정')

    def _read(self):
        for line in self.p.stdout:
            if line.startswith('{'): d = json.loads(line); self.q.put(d); send(rows=[r[:6] for r in d['rows']])


campeople.CamPeople = SimCam


def mark(n, i, kind, x, y, z, size, color, text=''):
    m = Marker(ns='logic', id=i, type=kind, text=text); m.header.frame_id = 'map'; m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, (x, y, z)); m.pose.orientation.w = 1.; m.scale.x, m.scale.y, m.scale.z = map(float, size); m.color.r, m.color.g, m.color.b, m.color.a = map(float, color); return m


# 구역(가는 곳은 초록), 추적 중인 후보(주황), 그 밖에 보이는 사람(파랑)
def tell(n, desk):
    pub = n.create_publisher(MarkerArray, 'sim/markers', 10)
    while True:
        time.sleep(.1)
        with desk.lock:
            s = desk.state(); m = desk.m; who = desk.people.people; seen = {k: (tuple(map(float, q)), st) for k, (q, st) in who.seen().items() if k in who.mine} if m and s['phase'] else {}; every = {k: tuple(map(float, q)) for k, q in who.visible().items()}; count = dict(m.choice.count) if m and m.choice else {}
        a = [Marker(action=Marker.DELETEALL)]; a[0].header.frame_id = 'map'
        for i, z in enumerate(desk.zones):
            b = z.box; go = s['phase'] in ('TO_WORKER', 'APPROACH', 'HANDOVER') and s['going'] == z.name; a += [mark(n, i, Marker.CUBE, (b[0] + b[2]) / 2, (b[1] + b[3]) / 2, -.05, (b[2] - b[0] - .1, b[3] - b[1] - .1, .01), (.1, .8, .3, .25) if go else (.4, .5, .9, .10)), mark(n, 10 + i, Marker.CYLINDER, *z.stop[:2], .01, (.16, .16, .02), (.1, .8, .3, 1) if go else (.6, .6, .6, .8))]
        q = s['corners']; col = {'': (.1, .9, 1, 1), 'LONGER': (1, .9, .1, 1), 'SEEN': (.2, .8, .2, 1), 'BLOCKED': (.9, .1, .1, 1), 'OUT': (.5, .5, .5, 1)}
        if q:                                                                    # 삼각형: 하늘색 갈 곳, 노랑 늘린 곳, 초록 찾아본 곳, 빨강 막힌 곳
            t = mark(n, 400, Marker.LINE_STRIP, 0, 0, .05, (.05, 0, 0), (.1, .9, 1, 1)); t.points = [Point(x=x, y=y, z=0.) for x, y, _ in [*q, q[0]]]; a.append(t)
            for i, (x, y, st) in enumerate(q): a += [mark(n, 410 + i, Marker.CYLINDER, x, y, .06, (.26, .26, .05), col[st]), mark(n, 420 + i, Marker.TEXT_VIEW_FACING, x, y, 1., (0, 0, .26), (0, 0, 0, 1), str(i + 1))]
        for k, q in every.items(): a.append(mark(n, 100 + k, Marker.CYLINDER, *q, .3, (.3, .3, .6), (.2, .5, 1, .9)))
        for k, (q, st) in seen.items(): a += [mark(n, 200 + k, Marker.CYLINDER, *q, .4, (.36, .36, .8), (1, .55, .1, 1) if st == 'SEEN' else (.9, .1, .1, 1)), mark(n, 300 + k, Marker.TEXT_VIEW_FACING, q[0], q[1] + .35, 1., (0, 0, .24), (1, 1, 1, 1), f'ID {k}')]
        pub.publish(MarkerArray(markers=a)); send(state=dict(s, zones=None), count=count, seen={k: st for k, (_, st) in seen.items()}, robot=n.last)


run = live.loop
def loop(n, desk, a): threading.Thread(target=tell, args=(n, desk), daemon=True).start(); run(n, desk, a)  # noqa: E302


live.loop = loop
if __name__ == '__main__': live.main()
