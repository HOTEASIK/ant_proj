"""같은 출발-도착 쌍을 모든 Planner에 무작위 순서로 요청하고 결과를 CSV로 저장한다."""
import csv, math, sys, time
import numpy as np, yaml
from scipy import ndimage
import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose

map_yaml, out, label, n_pairs = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
PLANNERS = ['NavFnDijkstra', 'NavFnAstar', 'Smac2D', 'ThetaStar']
m = yaml.safe_load(open(map_yaml)); res = m['resolution']; ox, oy = m['origin'][:2]
raw = open(map_yaml.rsplit('/', 1)[0] + '/' + m['image'], 'rb').read()
tok, i = [], 0
while len(tok) < 4:                                  # PGM 머리말
    j = raw.index(b'\n', i); line = raw[i:j]; i = j + 1
    if not line.startswith(b'#'): tok += line.split()
w, h = int(tok[1]), int(tok[2])
img = np.frombuffer(raw[i:i + w * h], np.uint8).reshape(h, w)[::-1]
occ = (255 - img) / 255.0
free = occ < m['free_thresh']
clear = ndimage.distance_transform_edt(~(occ > m['occupied_thresh'])) * res
lab, k = ndimage.label(free & (clear > 0.35))
big = np.argmax(np.bincount(lab.ravel())[1:]) + 1
cells = np.argwhere(lab == big)
rng = np.random.default_rng(42)
pairs = []
while len(pairs) < n_pairs:
    a, b = cells[rng.integers(len(cells), size=2)]
    if 10 <= np.hypot(*(a - b)) * res <= 35:
        pairs.append([(ox + (c[1] + .5) * res, oy + (c[0] + .5) * res) for c in (a, b)])

def pose(p):
    s = PoseStamped(); s.header.frame_id = 'map'
    s.pose.position.x, s.pose.position.y = map(float, p); s.pose.orientation.w = 1.0
    return s

rclpy.init(); node = rclpy.create_node('planner_bench')
cli = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
assert cli.wait_for_server(30), 'planner_server 없음'
def ask(pl, s, g):
    goal = ComputePathToPose.Goal(start=pose(s), goal=pose(g), planner_id=pl, use_start=True)
    f = cli.send_goal_async(goal); rclpy.spin_until_future_complete(node, f, timeout_sec=20)
    r = f.result().get_result_async(); rclpy.spin_until_future_complete(node, r, timeout_sec=30)
    return r.result().result
for _ in range(60):                                  # 서버 활성화 대기
    try:
        if ask('NavFnDijkstra', *pairs[0]).error_code == 0: break
    except Exception: pass
    time.sleep(1)
for pl in PLANNERS: ask(pl, *pairs[0])               # 첫 호출 준비 시간 제외
rows = []
for idx, (s, g) in enumerate(pairs):
    for pl in rng.permutation(PLANNERS):
        r = ask(str(pl), s, g)
        q = np.array([(p.pose.position.x, p.pose.position.y) for p in r.path.poses])
        row = dict(label=label, pair=idx, planner=pl, ok=int(r.error_code == 0 and len(q) > 1), error=r.error_code,
                   straight_m=math.dist(s, g), time_ms=(r.planning_time.sec + r.planning_time.nanosec / 1e9) * 1e3)
        if row['ok']:
            d = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]
            t = np.arange(0, d[-1], 0.05); x, y = np.interp(t, d, q[:, 0]), np.interp(t, d, q[:, 1])
            c = clear[((y - oy) / res).astype(int).clip(0, h - 1), ((x - ox) / res).astype(int).clip(0, w - 1)]
            a = np.unwrap(np.arctan2(np.diff(y[::5]), np.diff(x[::5])))
            row.update(length_m=d[-1], min_clear_m=c.min(), mean_clear_m=c.mean(), turn_deg=np.degrees(np.abs(np.diff(a)).sum()))
        rows.append(row)
with open(out, 'w', newline='') as f:
    wr = csv.DictWriter(f, fieldnames=list(rows[0]) + [k for k in ('length_m', 'min_clear_m', 'mean_clear_m', 'turn_deg') if k not in rows[0]])
    wr.writeheader(); wr.writerows(rows)
print(label, 'rows', len(rows), 'fail', sum(1 - r['ok'] for r in rows))
