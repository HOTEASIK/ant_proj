"""obstacles:=depth 설정 점검 (시뮬레이션 전용). OBSTACLES=depth ./sim.sh를 켠 뒤 ./sim.sh env /usr/bin/python3 depth_check.py
깊이 카메라 대신, 실제 자세로 계산한 가짜 점을 보낸다. 카메라처럼 앞 37도, 0.8~2.5 m만 보인다. 물체는 LiDAR에 안 보이는 높이 15 cm 팔레트다."""
import math
import os
import signal
import sys

if os.environ.get('ROS_DOMAIN_ID') != '79':
    sys.exit('도메인 79가 아님. ./sim.sh env로 실행')
sys.argv = [sys.argv[0], 'none']                        # sim_check의 준비 부분만 빌려 쓴다
HERE = os.path.dirname(os.path.realpath(__file__))
TEXT = open(os.path.join(HERE, 'sim_check.py'), encoding='utf8').read()
exec(TEXT[:TEXT.index("BASIC, CLICK = ")])
exec(TEXT[TEXT.index("message = PoseWithCovarianceStamped()"):TEXT.index("goals = ")])
import numpy as np                                                  # noqa: E402
from nav2_msgs.srv import ClearCostmapExceptRegion, ClearEntireCostmap    # noqa: E402
from nav_msgs.msg import OccupancyGrid                              # noqa: E402
from sensor_msgs.msg import PointCloud2                             # noqa: E402
from sensor_msgs_py import point_cloud2                             # noqa: E402
from std_msgs.msg import Header                                     # noqa: E402

BACK, HALF = 0.06, math.radians(18.5)                   # 카메라는 로봇 중심보다 6 cm 뒤
W, D, H = 0.25, 0.20, 0.15                              # 팔레트 반폭, 반깊이, 높이
fake = dict(on=False, box=None, blind=False)          # blind: 물체가 0.8 m 안에 들어와 점은 오지만 비어 있는 상황
closest = [9.0]
clock = {}
from rosgraph_msgs.msg import Clock                     # noqa: E402
node.create_subscription(Clock, '/clock', lambda m: clock.update(now=m.clock), qos_profile_sensor_data)
mark, clear = (node.create_publisher(PointCloud2, t, 10) for t in ('obstacle_cloud', 'obstacle_clear_cloud'))
grid = {}
node.create_subscription(OccupancyGrid, 'local_costmap/costmap', lambda m: grid.update(map=m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def send():
    if fake['box'] and seen['pose']:
        d = np.maximum(np.abs(np.array(seen['pose'][:2]) - fake['box']) - (W, D), 0)
        closest[0] = min(closest[0], float(np.hypot(*d)) - 0.189)
    if not fake['on'] or 'now' not in clock or not seen['pose']:
        return
    x, y, a = seen['pose']
    x, y = x - BACK * math.cos(a), y - BACK * math.sin(a)
    head = Header(stamp=clock['now'], frame_id='oakd_link')
    points = []
    if fake['box'] and not fake['blind']:
        for px in np.arange(-W, W + .001, .03):
            for py in np.arange(-D, D + .001, .03):
                dx, dy = fake['box'][0] + px - x, fake['box'][1] + py - y
                fx, fy = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
                if abs(math.atan2(fy, fx)) < HALF and 0.8 < math.hypot(fx, fy) < 2.5:
                    points += [(fx, fy, z - 0.244) for z in (0.06, 0.10, H)]
    mark.publish(point_cloud2.create_cloud_xyz32(head, points))
    # 낮은 물체 위로 보이는 먼 점도 그대로 보낸다 (물체를 지우던 원인)
    clear.publish(point_cloud2.create_cloud_xyz32(head, [(2.9 * math.cos(b), 2.9 * math.sin(b), 0.1) for b in np.linspace(-HALF, HALF, 60)]))


node.create_timer(0.2, send)


def cells():
    """팔레트 자리에 남은 장애물 칸 수 (odom 좌표의 지도라 로봇 기준으로 옮겨 센다)"""
    from tf2_ros import Buffer, TransformListener
    if 'tf' not in fake:
        helper = rclpy.create_node('depth_check_tf', namespace='robot4', cli_args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        fake['tf'] = Buffer()
        fake['listener'] = TransformListener(fake['tf'], helper, spin_thread=True)
        spin(2)
    m = grid['map']
    t = fake['tf'].lookup_transform('odom', 'base_link', rclpy.time.Time()).transform
    a = 2 * math.atan2(t.rotation.z, t.rotation.w)
    x, y, b = seen['pose']
    i, j = np.nonzero(np.array(m.data).reshape(m.info.height, m.info.width) >= 100)
    ox, oy = m.info.origin.position.x + (j + .5) * m.info.resolution - t.translation.x, m.info.origin.position.y + (i + .5) * m.info.resolution - t.translation.y
    gx, gy = x + ox * math.cos(b - a) - oy * math.sin(b - a), y + ox * math.sin(b - a) + oy * math.cos(b - a)
    return int(((abs(gx - fake['box'][0]) < W + .1) & (abs(gy - fake['box'][1]) < D + .1)).sum())


def service(kind, name, request):
    client = node.create_client(kind, name)
    assert client.wait_for_service(5)
    future = client.call_async(request)
    spin(5, future.done)
    spin(1.0)
    return future.done()


def cancel(process):
    process.send_signal(signal.SIGINT)
    return finish(process, 30)


ONLY_CLEAR = os.environ.get('ONLY') == 'D5'      # 마지막 항목만 볼 때
# 1 점이 없으면 움직이지 않는다
if not ONLY_CLEAR:
    home = seen['pose']
    process = start('go', 'robot', 1.2, 5.7, -90, '--speed', 50)
    spin(22)
    gone, text = moved(home), cancel(process)
    check('D1 점이 안 오면 안 움직임', gone < 0.03, f"{gone:.3f} m, {'출발함' if '출발. ' in text else text.strip()[-80:]}")
    fake['on'] = True
    spin(4)
    # 2, 3 LiDAR에 안 보이는 팔레트가 길 가운데 있다. 두 속도로 오간다
    fake['box'] = (1.87, 7.1)
    for label, goal, speed in (('D2 50%로 낮은 팔레트를 피해 도착', (1.2, 5.7, -90), 50), ('D3 100%로 낮은 팔레트를 피해 도착', (2.4, 8.2, 90), 100)):
        closest[0] = 9.0
        text = finish(start('go', 'robot', *goal, '--speed', speed), 150)
        check(label, '도착.' in text and closest[0] > 0, f'겉면 최소 거리 {closest[0] * 100:.0f} cm. {text.strip().splitlines()[-1][:60]}')
    # 4 달리는 중 점이 끊기면 멈춘다
    fake['box'] = None
    process = start('go', 'robot', 1.2, 5.7, -90, '--speed', 100)
    going = spin(40, lambda: seen['speed'] > 0.2)
    fake['on'], at = False, seen['pose']
    stopped = spin(5, lambda: seen['speed'] < 0.02)
    check('D4 달리는 중 점이 끊기면 멈춤', going and stopped, f'{moved(at):.2f} m 만에')
    cancel(process)
# 5 복구 때처럼 지도를 비워도 바로 앞 물체는 남는다. 통째로 비우면 사라진다
fake.update(on=True, box=None)
spin(3)
text = finish(start('go', 'robot', 1.5, 7.3, -90, '--speed', 100), 100)     # 앞이 빈 곳으로 간다
print('자리 옮김:', text.strip().splitlines()[-1][:60], flush=True)
x, y, a = seen['pose']
fake['box'] = (x + 0.95 * math.cos(a), y + 0.95 * math.sin(a))
spin(3)
seen_count, fake['blind'] = cells(), True
spin(2)
first_count = cells()
service(ClearCostmapExceptRegion, 'local_costmap/clear_except_local_costmap', ClearCostmapExceptRegion.Request(reset_distance=2.0))
kept = cells()
service(ClearEntireCostmap, 'local_costmap/clear_entirely_local_costmap', ClearEntireCostmap.Request())
check('D5 둘레를 남기고 비우면 앞 물체가 남음', kept > 0 and cells() == 0, f'보일 때 {seen_count}칸, 안 보이게 된 뒤 {first_count}칸 → 남기고 비움 {kept}칸 → 통째로 비움 {cells()}칸')
print('모두 통과' if not bad else f'{bad}개 실패')
sys.stdout.flush()
os._exit(bool(bad))       # tf를 듣는 스레드가 남아 있어 바로 끝낸다
