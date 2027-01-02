"""Planner 비교 (로봇은 움직이지 않는다). planner.sh가 부른다. 사용: planner_bench.py <R0.45|R1.00> <결과 CSV>
같은 출발-도착 140쌍을 모든 Planner에 무작위 순서로 요청한다: 칸막이 건너편 50, 같은 방 50, 상자가 있는 건너편 40(상자 지도 8장 × 5쌍)."""
import csv, math, os, sys, tempfile, time
import numpy as np, rclpy, yaml
from PIL import Image
from scipy import ndimage
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import LoadMap
from make_params import PLANNERS
LABEL, OUT = sys.argv[1:3]; P = list(PLANNERS); DIV = 4.85
D = os.path.expanduser('~/claude/arena_world/maps/mdf_arena/'); Y = yaml.safe_load(open(D + 'map.yaml')); RES = Y['resolution']; ox, oy = Y['origin'][:2]
IMG = np.array(Image.open(D + 'map.pgm')); TMP = tempfile.mkdtemp(prefix='navstudy_')
# 씨앗을 고정해 언제 돌려도 같은 140쌍이 나온다
rng = np.random.default_rng(42)


def draw(box):
    """상자를 그린 지도 사본. (yaml 경로, 벽까지 거리)"""
    a = IMG[::-1].copy()
    # 0.4 m 상자를 벽으로 그린다
    if box:
        x, y = box; a[int((y - .2 - oy) / RES):int(round((y + .2 - oy) / RES)), int((x - .2 - ox) / RES):int(round((x + .2 - ox) / RES))] = 0
    name = f'{TMP}/m{len(os.listdir(TMP))}'; Image.fromarray(a[::-1]).save(name + '.pgm')
    with open(name + '.yaml', 'w') as fh: yaml.safe_dump(dict(Y, image=name + '.pgm'), fh)
    return name + '.yaml', ndimage.distance_transform_edt(a > 250) * RES


# 로봇이 설 수 있는 칸: 벽에서 0.30 m 넘게 떨어졌고 서로 이어진 가장 큰 곳
def cells(clear):
    lab, _ = ndimage.label(clear > .30); return np.argwhere(lab == np.argmax(np.bincount(lab.ravel())[1:]) + 1)


# 출발과 도착을 뽑는다. DIV는 두 방을 나누는 칸막이의 y 좌표
def pairs(clear, kind, n):
    c = cells(clear); out = []
    while len(out) < n:
        a, b = ((ox + (q[1] + .5) * RES, oy + (q[0] + .5) * RES) for q in c[rng.integers(len(c), size=2)])
        if ((a[1] - DIV) * (b[1] - DIV) < 0) == (kind != 'same') and math.dist(a, b) >= 1.5: out.append((a, b))
    return out


sets = []; y0, c0 = draw(None); sets += [(y0, c0, 'cross', pairs(c0, 'cross', 50)), (y0, c0, 'same', pairs(c0, 'same', 50))]
for k in range(8):
    g = rng.uniform(.60, .80)                            # 상자 옆에 남는 틈
    if k % 2 == 0: box = (3.05 - g - .2 if k % 4 == 0 else 1.88 + g + .2, rng.uniform(4.8, 5.1))      # 통로 안: 한쪽 틈만 지날 수 있다
    else: box = (rng.uniform(1.4, 2.4), rng.uniform(2.6, 3.6))                                       # 안쪽 방
    y, c = draw(box); sets.append((y, c, 'box', pairs(c, 'box', 5)))
rclpy.init(); n = rclpy.create_node('planner_bench'); cli = ActionClient(n, ComputePathToPose, 'compute_path_to_pose'); lm = n.create_client(LoadMap, 'map_server/load_map')
assert cli.wait_for_server(30) and lm.wait_for_service(30), 'planner_server 또는 map_server 없음'


def pose(p, a):
    s = PoseStamped(); s.header.frame_id = 'map'; s.pose.position.x, s.pose.position.y = map(float, p); s.pose.orientation.z, s.pose.orientation.w = math.sin(a / 2), math.cos(a / 2); return s


# Planner 하나에 경로를 묻는다
def ask(pl, s, g):
    a = math.atan2(g[1] - s[1], g[0] - s[0]); f = cli.send_goal_async(ComputePathToPose.Goal(start=pose(s, a), goal=pose(g, a), planner_id=pl, use_start=True))
    rclpy.spin_until_future_complete(n, f, timeout_sec=10); r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20); return r.result().result


# planner_server가 켜질 때까지 기다린다
for _ in range(60):
    try:
        if ask(P[0], *sets[0][3][0]).error_code == 0: break
    except Exception: pass
    time.sleep(1)
else: sys.exit('planner_server가 준비되지 않음')
for pl in P: ask(pl, *sets[0][3][0])                     # 첫 호출의 준비 시간은 뺀다
F = ['label', 'pair', 'kind', 'planner', 'ok', 'error', 'time_ms', 'length_m', 'min_clear_m', 'turn_deg']; rows = []; idx = 0
# 지도를 바꿔 넣고, 같은 쌍을 모든 Planner에 무작위 순서로 묻는다
for my, clear, kind, ps in sets:
    f = lm.call_async(LoadMap.Request(map_url=my)); rclpy.spin_until_future_complete(n, f, timeout_sec=10); assert f.result().result == 0, '지도 바꾸기 실패'
    e = time.time() + 2.5                                # 전역 비용 지도는 1 Hz로 바뀐다
    while time.time() < e: rclpy.spin_once(n, timeout_sec=.1)
    for s, g in ps:
        for pl in map(str, rng.permutation(P)):
            r = ask(pl, s, g); q = np.array([(p.pose.position.x, p.pose.position.y) for p in r.path.poses]); ms = (r.planning_time.sec + r.planning_time.nanosec / 1e9) * 1e3
            row = dict(label=LABEL, pair=idx, kind=kind, planner=pl, ok=int(r.error_code == 0 and len(q) > 1 and ms <= 1000), error=r.error_code, time_ms=round(ms, 2))
            if len(q) > 1:
                # 길이, 벽까지의 최소 거리, 꺾인 각도의 합을 잰다. 경로를 0.05 m 간격으로 다시 나눠 점 간격의 차이를 없앤다
                d = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]; t = np.arange(0, d[-1], .05); x, y = np.interp(t, d, q[:, 0]), np.interp(t, d, q[:, 1])
                a = np.unwrap(np.arctan2(np.diff(y[::5]), np.diff(x[::5])))
                row.update(length_m=round(d[-1], 3), min_clear_m=round(float(clear[((y - oy) / RES).astype(int), ((x - ox) / RES).astype(int)].min()), 3), turn_deg=round(float(np.degrees(np.abs(np.diff(a)).sum())), 1))
            rows.append(row)
        idx += 1
with open(OUT, 'w', newline='') as fh: w = csv.DictWriter(fh, F); w.writeheader(); w.writerows(rows)
print(LABEL, '경로', len(rows), '실패', sum(1 - r['ok'] for r in rows))
