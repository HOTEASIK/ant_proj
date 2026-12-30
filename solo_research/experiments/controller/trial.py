"""Controller 비교. 사용법: trial.py <블록: clear|box> <반복 수> <결과 CSV>
같은 통로를 왕복하며 Controller 순서를 무작위로 섞는다. 시간은 시뮬레이션 시간이다."""
import csv, math, os, subprocess, sys
import numpy as np, rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data as SENSOR
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
block, reps, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
A, B = (-4.0, -6.5, -math.pi / 2), (-4.0, -0.5, math.pi / 2)   # 폭 약 2 m 통로의 양 끝
rclpy.init(); n = rclpy.create_node('trial', parameter_overrides=[Parameter('use_sim_time', value=True)])
S = dict(odom=[], scan=[], rec=0)
n.create_subscription(Odometry, 'odom', lambda m: S['odom'].append((m.header.stamp.sec + m.header.stamp.nanosec / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, m.twist.twist.angular.z)), SENSOR)
def scan(m):
    r = np.array(m.ranges); r = r[np.isfinite(r) & (r > max(m.range_min, 0.17))]
    if len(r): S['scan'].append(float(r.min()))
n.create_subscription(LaserScan, 'scan', scan, SENSOR)
sel = n.create_publisher(String, 'controller_selector', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose'); assert nav.wait_for_server(20), 'navigate_to_pose 없음'
pid = subprocess.run(['pgrep', '-x', 'controller_serv'], capture_output=True, text=True).stdout.split()
pid = [p for p in pid if b'GZ_PARTITION=navstudy79' in open(f'/proc/{p}/environ', 'rb').read()][0]
cpu = lambda: sum(map(int, open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()[11:13])) / os.sysconf('SC_CLK_TCK')
now = lambda: n.get_clock().now().nanoseconds / 1e9
import time
def go(ctrl, g, limit=90):
    sel.publish(String(data=ctrl)); t0 = time.time()
    while time.time() - t0 < 1.0: rclpy.spin_once(n, timeout_sec=.05)
    p = PoseStamped(); p.header.frame_id = 'map'; p.pose.position.x, p.pose.position.y = g[:2]
    p.pose.orientation.z, p.pose.orientation.w = math.sin(g[2] / 2), math.cos(g[2] / 2)
    S.update(odom=[], scan=[], rec=0); s0, c0, w0 = now(), cpu(), time.time()
    f = nav.send_goal_async(NavigateToPose.Goal(pose=p), feedback_callback=lambda m: S.update(rec=m.feedback.number_of_recoveries))
    rclpy.spin_until_future_complete(n, f, timeout_sec=10); h = f.result()
    if not h or not h.accepted: return dict(ok=0, note='거부')
    r = h.get_result_async(); note = ''
    while not r.done():
        rclpy.spin_once(n, timeout_sec=.05)
        if now() - s0 > limit: h.cancel_goal_async(); note = '시간초과'; rclpy.spin_until_future_complete(n, r, timeout_sec=10); break
    T, C, W = now() - s0, cpu() - c0, time.time() - w0
    o = np.array(S['odom']); t = np.arange(o[0, 0], o[-1, 0], 0.1)
    v, wz = np.interp(t, o[:, 0], o[:, 3]), np.interp(t, o[:, 0], o[:, 4])
    v = np.convolve(v, np.ones(3) / 3, 'same')[1:-1]
    return dict(ok=int(r.done() and r.result().status == 4), time_s=round(T, 2), length_m=round(float(np.hypot(*np.diff(o[:, 1:3], axis=0).T).sum()), 3),
        min_scan_m=round(min(S['scan']), 3), acc95=round(float(np.percentile(np.abs(np.diff(v)) / .1, 95)), 3),
        wz_rough=round(float(np.abs(np.diff(wz)).sum()), 2), vmax=round(float(v.max()), 3), cpu_pct=round(100 * C / W, 1), rtf=round(T / W, 2), recov=S['rec'], note=note)
rng = np.random.default_rng({'clear': 1, 'box': 2}.get(block, 3)); go('DWB', A)           # 시작 위치로 이동(기록 안 함)
w = None
with open(out, 'w', newline='') as fh:
    k = 0
    for rep in range(reps):
        for c in rng.permutation(['DWB', 'MPPI', 'RPP']):
            for d, g in (('A-B', B), ('B-A', A)):
                r = dict(block=block, rep=rep, controller=c, dir=d, **go(str(c), g)); k += 1
                if w is None: w = csv.DictWriter(fh, fieldnames=['block', 'rep', 'controller', 'dir', 'ok', 'time_s', 'length_m', 'min_scan_m', 'acc95', 'wz_rough', 'vmax', 'cpu_pct', 'rtf', 'recov', 'note']); w.writeheader()
                w.writerow(r); fh.flush(); print(r, flush=True)
