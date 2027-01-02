"""실험 A의 한 세션. sim.sh가 켜진 뒤 실행한다.
 지도 작성: session.py mapping
 실험:     session.py <amcl|slam> <ok|wheel> <블록 번호> <결과 CSV> [주행 수]
한 세션은 상황 3 × 방향 2 = 6회, 순서는 무작위다. 출발 자세·틀린 초기 위치·상자 위치는 (블록, 상황, 방향)으로 정해져
두 방식이 똑같은 조건을 받는다. 매번 로봇을 출발 자세로 옮겨 놓으므로 앞 주행의 실패가 다음에 영향을 주지 않는다. 시간은 시뮬레이션 시간."""
import csv, json, math, os, subprocess, sys, time
import numpy as np, rclpy, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as Q
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
H = os.path.dirname(os.path.abspath(__file__)); MODE = sys.argv[1]
# 왕복하는 두 자리 (x, y, 방향)
P1, P2 = (0.7, 1.0, -math.pi / 2), (2.3, 7.6, math.pi / 2)
LIMIT, NEAR, HOLD = 90., 0.10, 2.0      # 주행 제한 [s], 복구로 보는 오차 [m], 유지 시간 [s]
rclpy.init(args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
n = rclpy.create_node('trial', namespace='robot4', parameter_overrides=[Parameter('use_sim_time', value=True)])
buf = Buffer(); tl = TransformListener(buf, n); stf = StaticTransformBroadcaster(n)
# S: 콜백과 공유하는 상태 (gt 실제 자세, rows 실제와 추정을 짝지은 것, rec 복구 횟수). C: 만들어 둔 서비스 연결
S = dict(gt=None, odom=None, pend=[], rows=[], scan=[], rec=0, last=0.); C = {}
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
sec = lambda t: t.sec + t.nanosec / 1e9
p3 = lambda p: (p.position.x, p.position.y, yaw(p.orientation))
# mul: 자세 a 위에 b를 더함. inv: 자세를 거꾸로
mul = lambda a, b: (a[0] + b[0] * math.cos(a[2]) - b[1] * math.sin(a[2]), a[1] + b[0] * math.sin(a[2]) + b[1] * math.cos(a[2]), wrap(a[2] + b[2]))
inv = lambda a: (-a[0] * math.cos(a[2]) - a[1] * math.sin(a[2]), a[0] * math.sin(a[2]) - a[1] * math.cos(a[2]), -a[2])
# 가제보가 알려 주는 실제 자세. 0.1초에 하나만 남긴다
def on_gt(m):
    S['gt'] = p3(m.pose.pose); t = sec(m.header.stamp)
    if t - S['last'] >= .1 or t < S['last']: S['last'] = t; S['pend'].append((t, m.header.stamp, S['gt']))
# 가장 가까운 LiDAR 거리
def on_scan(m):
    r = np.array(m.ranges); r = r[np.isfinite(r) & (r > .17)]
    if len(r): S['scan'].append((sec(m.header.stamp), float(r.min())))
n.create_subscription(Odometry, 'sim_ground_truth_pose', on_gt, Q)
n.create_subscription(Odometry, 'odom', lambda m: S.update(odom=p3(m.pose.pose)), Q)
n.create_subscription(LaserScan, 'scan', on_scan, Q)
ip = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
now = lambda: n.get_clock().now().nanoseconds / 1e9
def step():
    """메시지를 받고, 같은 시각의 실제 자세와 추정 자세(map → base_link)를 짝지어 rows에 모은다."""
    rclpy.spin_once(n, timeout_sec=.02)
    # 추정 자세가 도착하도록 0.3초 기다렸다가 같은 시각끼리 짝짓는다
    while S['pend'] and now() - S['pend'][0][0] > .3:
        t, stamp, g = S['pend'][0]
        try: w = buf.lookup_transform('map', 'base_link', stamp).transform; e = (w.translation.x, w.translation.y, yaw(w.rotation))
        except Exception:
            if now() - t < 1.5: break
            e = (np.nan,) * 3
        S['pend'].pop(0); S['rows'].append((t, *g, *e))
# 시뮬레이션 시간으로 s초 기다린다
def sim_wait(s):
    t, w = now(), time.time()
    while now() - t < s and time.time() - w < 10 * s + 5: step()
# 서비스를 부르고 답을 기다린다. 답이 없으면 None
def call(typ, name, q, to=5.):
    c = C.get(name) or C.setdefault(name, n.create_client(typ, name))
    ok = c.wait_for_service(5); f = c.call_async(q) if ok else None; e = time.time() + to
    while ok and not f.done() and time.time() < e: step()
    if ok and f.done(): return f.result()
    n.destroy_client(C.pop(name)); return None              # 바쁠 때 응답을 한 번 놓치면 그 연결로는 계속 안 오므로 새로 만든다
# Nav2 노드를 준비 → 켜기 순서로 켠다
def up(names, limit=70):
    left, e = list(names), time.time() + limit
    while left and time.time() < e:
        for x in list(left):
            g = lambda: (lambda r: r.current_state.label if r else None)(call(GetState, x + '/get_state', GetState.Request(), 3))
            s = g()
            if s in ('unconfigured', 'inactive'):
                q = ChangeState.Request(); q.transition.id = 1 if s == 'unconfigured' else 3; call(ChangeState, x + '/change_state', q, 10); s = g()
            if s == 'active': left.remove(x)
    if left: sys.exit(f'켜지지 않음: {left}')
# 가제보 서비스를 부른다 (물체 만들기, 옮기기)
def gz(service, req, typ, rep='gz.msgs.Boolean'):
    for _ in range(4):
        r = subprocess.run(['gz', 'service', '-s', '/world/mdf_arena/' + service, '--reqtype', typ, '--reptype', rep, '--timeout', '3000', '--req', req], capture_output=True, text=True)
        if 'true' in r.stdout: return
    sys.exit(f'gz {service} 실패 {r.stdout} {r.stderr}')
def put(name, x, y, a, z=0.01): gz('set_pose', f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{z: {math.sin(a / 2)}, w: {math.cos(a / 2)}}}', 'gz.msgs.Pose')
def static(T):
    t = TransformStamped(); t.header.frame_id, t.child_frame_id = 'map', 'slam_map'; t.header.stamp = n.get_clock().now().to_msg()
    t.transform.translation.x, t.transform.translation.y = float(T[0]), float(T[1]); t.transform.rotation.z, t.transform.rotation.w = math.sin(T[2] / 2), math.cos(T[2] / 2); stf.sendTransform(t)
def init_pose(p):
    """RViz의 2D Pose Estimate와 같은 불확실성으로 초기 위치를 준다. SLAM은 자기 지도 좌표로 바꿔 준다."""
    m = PoseWithCovarianceStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = 'map'
    if MODE == 'slam': p = mul(inv(ALIGN), p); m.header.frame_id = 'slam_map'
    m.pose.pose.position.x, m.pose.pose.position.y = float(p[0]), float(p[1]); m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
    m.pose.covariance[0] = m.pose.covariance[7] = .25; m.pose.covariance[35] = .068; ip.publish(m)
# 지금 추정한 자세
def est():
    try: w = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform; return (w.translation.x, w.translation.y, yaw(w.rotation))
    except Exception: return None
NAV = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor']
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
def drive(g):
    """목표로 보낸다. (Nav2 상태, 걸린 시간)"""
    p = PoseStamped(); p.header.frame_id = 'map'; p.pose.position.x, p.pose.position.y = g[:2]; p.pose.orientation.z, p.pose.orientation.w = math.sin(g[2] / 2), math.cos(g[2] / 2)
    S['rec'] = 0; t0 = now(); h = None
    for _ in range(3):
        f = nav.send_goal_async(NavigateToPose.Goal(pose=p), feedback_callback=lambda m: S.update(rec=m.feedback.number_of_recoveries)); e = time.time() + 5
        while not f.done() and time.time() < e: step()
        h = f.result() if f.done() else None
        if h and h.accepted: break
    if not h or not h.accepted: return 'rejected', 0.
    r = h.get_result_async(); w = time.time()
    while not r.done() and now() - t0 < LIMIT and time.time() - w < 3 * LIMIT: step()
    if r.done(): return {4: 'ok', 5: 'canceled', 6: 'aborted'}.get(r.result().status, str(r.result().status)), now() - t0
    T = now() - t0; f = h.cancel_goal_async(); e = time.time() + 5
    while not r.done() and time.time() < e: step()
    return 'timeout', T
# 여기서부터 실행. 먼저 실제 자세와 odom이 오는지 본다
e = time.time() + 25
while time.time() < e and not (S['gt'] and S['odom']): step()
if not S['gt'] or not S['odom']: sys.exit('실제 자세나 odom이 오지 않음')

# 지도 작성: 경기장을 한 바퀴 돌아 SLAM 지도를 만들고, 경기장 좌표와 맞추는 값을 저장한다
if MODE == 'mapping':
    put('robot4/turtlebot4', *P2); sim_wait(2); up(['map_server'])
    T0 = mul(S['gt'], inv(S['odom'])); static(T0); sim_wait(1); up(['slam_toolbox']); sim_wait(3); up(NAV); assert nav.wait_for_server(20)
    S['rows'].clear()
    for g in ((2.4, 5.6, -1.57), (2.4, 4.0, -1.57), (2.3, 1.0, 3.14), (0.7, 1.0, 1.57), (0.8, 3.8, 0.), (2.4, 4.0, 1.57), (2.4, 5.8, 1.57), (0.8, 5.8, 1.57), (0.8, 7.4, 0.), P2): print(g, *drive(g), flush=True)
    sim_wait(2); a = np.array(S['rows']); a = a[np.isfinite(a).all(1)]
    # SLAM 좌표 → 경기장 좌표를 최소제곱으로 맞춘다
    s = np.array([mul(inv(T0), r[4:7]) for r in a]); G = a[:, 1:3]; X = s[:, :2]; gm, xm = G.mean(0), X.mean(0)
    c = (((X - xm) * (G - gm)).sum()); d = ((X - xm)[:, 0] * (G - gm)[:, 1] - (X - xm)[:, 1] * (G - gm)[:, 0]).sum(); th = math.atan2(d, c)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]); t = gm - R @ xm; res = np.hypot(*(X @ R.T + t - G).T)
    print('정렬 전 오차 중앙값', round(float(np.median(np.hypot(*(a[:, 4:6] - G).T))), 3), '정렬 후 중앙값/95%', np.round(np.percentile(res, [50, 95]), 3), 'n', len(a))
    from slam_toolbox.srv import SerializePoseGraph
    os.makedirs(H + '/map', exist_ok=True); r = call(SerializePoseGraph, 'slam_toolbox/serialize_map', SerializePoseGraph.Request(filename=H + '/map/arena'), 20); print('저장', r)
    json.dump([float(t[0]), float(t[1]), th], open(H + '/map/align.json', 'w')); sys.exit(0)

WHEEL, BLOCK, OUT = sys.argv[2], int(sys.argv[3]), sys.argv[4]; MAXN = int(sys.argv[5]) if len(sys.argv) > 5 else 6
ALIGN = tuple(json.load(open(H + '/map/align.json'))) if MODE == 'slam' else None
D = os.path.expanduser('~/claude/arena_world/maps/mdf_arena/'); my = yaml.safe_load(open(D + 'map.yaml')); free = distance_transform_edt(np.array(Image.open(D + 'map.pgm'))[::-1] > 250) * my['resolution']
# 그 자리에서 벽까지의 거리
def room(x, y):
    i, j = int((x - my['origin'][0]) / my['resolution']), int((y - my['origin'][1]) / my['resolution'])
    return free[j, i] if 0 <= j < free.shape[0] and 0 <= i < free.shape[1] else 0
exe = {'amcl': 'nav2_amcl/amcl', 'slam': 'localization_slam_toolbox_node'}[MODE]
# 위치 추정 프로세스를 찾아 CPU를 잰다. GZ_PARTITION이 같은 것만 골라 다른 실험의 것과 섞지 않는다
pid = [p for p in os.listdir('/proc') if p.isdigit() and os.path.exists(f'/proc/{p}/cmdline') and open(f'/proc/{p}/cmdline', 'rb').read().split(b'\0')[0].decode().endswith(exe) and b'GZ_PARTITION=' + os.environ['GZ_PARTITION'].encode() + b'\0' in open(f'/proc/{p}/environ', 'rb').read()]
assert len(pid) == 1, f'위치 추정 프로세스 {pid}'
cpu = lambda: sum(map(int, open(f'/proc/{pid[0]}/stat').read().rsplit(')', 1)[1].split()[11:13])) / os.sysconf('SC_CLK_TCK')
# 상자 두 개를 만들어 경기장 밖에 둔다
for k in (1, 2):
    gz('create', f'pose: {{position: {{x: {20 + 2 * k}, y: 0, z: 0.25}}}}, sdf: "<sdf version=\\"1.9\\"><model name=\\"box{k}\\"><static>false</static><link name=\\"l\\"><inertial><mass>40</mass><inertia><ixx>1.4</ixx><iyy>1.4</iyy><izz>1.1</izz></inertia></inertial><collision name=\\"c\\"><geometry><box><size>0.4 0.4 0.5</size></box></geometry></collision><visual name=\\"v\\"><geometry><box><size>0.4 0.4 0.5</size></box></geometry></visual></link></model></sdf>"', 'gz.msgs.EntityFactory')
put('robot4/turtlebot4', *P2); sim_wait(2)
if MODE == 'slam': static(ALIGN)
up(['map_server', {'amcl': 'amcl', 'slam': 'slam_toolbox'}[MODE]])
for _ in range(20):
    init_pose(S['gt']); sim_wait(1.5); x = est()
    if x and math.dist(x[:2], S['gt'][:2]) < .3: break
else: sys.exit(f'초기 위치가 적용되지 않음 {x} {S["gt"]}')
up(NAV); assert nav.wait_for_server(20); print('준비', flush=True)

if os.environ.get('INIT_TEST'):                            # 초기 위치가 실제로 적용되는지: 0.5 m, 1.5 m, P1만큼 틀리게 주고 추정이 어디로 가는지 본다
    for w in ((S['gt'][0] - .43, S['gt'][1] + .26, S['gt'][2] + .52), (S['gt'][0] - 1.5, S['gt'][1], S['gt'][2]), P1):
        g = S['gt']; S['rows'].clear(); t0 = now(); init_pose(w); sim_wait(3); a = np.array(S['rows'])
        print('준 위치', np.round(w, 2), '실제', np.round(g, 2), '추정(시각, x, y, 방향)', [tuple(np.round((r[0] - t0, *r[4:7]), 2).tolist()) for r in a[::3]], flush=True)
    sys.exit(0)
# 상황 3개 × 방향 2개. 순서만 섞고, 조건은 (블록, 상황, 방향)으로 정해져 두 방식이 같다
runs = [(c, d) for c in ('normal', 'wrong_init', 'boxes') for d in (0, 1)]
order = np.random.default_rng([99, BLOCK, MODE == 'slam', WHEEL == 'wheel']).permutation(6)[:MAXN]
for cond, d in (runs[i] for i in order):
    rng = np.random.default_rng([BLOCK, ('normal', 'wrong_init', 'boxes').index(cond), d]); A, B = ((P1, P2), (P2, P1))[d]
    st = (A[0] + rng.uniform(-.1, .1), A[1] + rng.uniform(-.1, .1), A[2] + math.radians(rng.uniform(-10, 10)))
    bx = [(rng.uniform(.8, 1.2), rng.uniform(2.7, 3.3)), (rng.uniform(.8, 1.2), rng.uniform(6.0, 6.6))]      # 오른쪽으로 1.6 m 이상 남는다
    off = (0., 0., 0.)
    # 처음 위치를 0.5 m, 30도 틀리게 준다. 벽 속은 피한다
    if cond == 'wrong_init':
        while True:
            a = rng.uniform(-math.pi, math.pi); off = (.5 * math.cos(a), .5 * math.sin(a), math.radians(30) * rng.choice([-1, 1]))
            if room(st[0] + off[0], st[1] + off[1]) > .25: break
    for k in (1, 2): put(f'box{k}', *(bx[k - 1] if cond == 'boxes' else (20 + 2 * k, 0)), 0, .251)
    put('robot4/turtlebot4', *st); sim_wait(1.5); g = S['gt']; assert math.dist(g[:2], st[:2]) < .1, f'옮기기 실패 {g} {st}'
    w = (g[0] + off[0], g[1] + off[1], wrap(g[2] + off[2])); t_init = now(); init_pose(w)
    for i in range(3):                                     # 받지 못했으면 다시 준다: 추정이 준 위치 근처로 옮겨 왔는지 확인
        sim_wait(1.6); x = est()
        if x and (math.dist(x[:2], w[:2]) < .3 or MODE == 'slam' and math.dist(x[:2], g[:2]) < .3): break      # SLAM은 받자마자 실제 위치로 고치기도 한다
        t_init = now(); init_pose(w)
    for c in ('global', 'local'): call(ClearEntireCostmap, f'{c}_costmap/clear_entirely_{c}_costmap', ClearEntireCostmap.Request())
    # 달린다. 걸린 시간과 CPU를 함께 잰다
    sim_wait(1.); t_go = now(); w0, c0 = time.time(), cpu(); status, T = drive(B); W, cp = time.time() - w0, cpu() - c0; sim_wait(1.)
    # err: 위치 오차 (m), ye: 방향 오차 (도)
    a = np.array(S['rows']); a = a[a[:, 0] >= t_init + .1]; err = np.hypot(a[:, 4] - a[:, 1], a[:, 5] - a[:, 2]); ye = np.degrees(np.abs((a[:, 6] - a[:, 3] + math.pi) % (2 * math.pi) - math.pi)); t = a[:, 0]
    good = err <= NEAR; rec = np.nan
    for i in np.flatnonzero(good):                          # 0.10 m 이하가 2초 이어진 첫 시각
        if t[-1] - t[i] >= HOLD and good[(t >= t[i]) & (t <= t[i] + HOLD)].all(): rec = t[i] - t_init; break
    # 보통은 출발 뒤부터, 틀린 위치로 시작했으면 바로잡은 뒤부터 오차를 본다
    k = (t >= t_go) if cond != 'wrong_init' else (t >= max(t_go, t_init + rec)) if np.isfinite(rec) else t < 0
    q = lambda v, p: round(float(np.nanpercentile(v[k], p)), 4) if k.any() and np.isfinite(v[k]).any() else np.nan
    ge = math.dist(S['gt'][:2], B[:2]); sc = [r for s, r in S['scan'] if s >= t_go]
    row = dict(method=MODE, wheel=WHEEL, block=BLOCK, cond=cond, dir=d, status=status, time_s=round(T, 2), goal_err=round(ge, 3), final_err=round(float(err[-1]), 4), err50=q(err, 50), err95=q(err, 95), errmax=q(err, 100), yaw95=q(ye, 95),
               recover_s=round(float(rec), 2), missing=round(float(np.isnan(err).mean()), 3), min_scan=round(min(sc), 3) if sc else np.nan, nav_recov=S['rec'], cpu_pct=round(100 * cp / max(T, .1), 2), rtf=round(T / W, 2), load=round(os.getloadavg()[0], 1))
    # 한 번 달릴 때마다 바로 저장한다. 중간에 끊겨도 앞의 결과가 남는다
    new = not os.path.exists(OUT)
    with open(OUT, 'a', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=list(row))
        if new: wr.writeheader()
        wr.writerow(row)
    raw = os.path.splitext(OUT)[0] + '_raw'; os.makedirs(raw, exist_ok=True); np.savez_compressed(f'{raw}/{MODE}_{WHEEL}_{BLOCK}_{cond}_{d}.npz', rows=a, t_init=t_init, t_go=t_go, off=off)
    S['rows'].clear(); S['scan'].clear(); print(row, flush=True)
