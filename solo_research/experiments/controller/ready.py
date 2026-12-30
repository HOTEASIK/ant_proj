"""관리 노드가 멈춰도 map_server와 amcl을 직접 활성화하고 초기 위치를 준다. 인자: x y yaw(rad)"""
import math, sys, time, rclpy
from rclpy.parameter import Parameter
from lifecycle_msgs.srv import ChangeState, GetState
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init(); n = rclpy.create_node('ready', parameter_overrides=[Parameter('use_sim_time', value=True)])
def call(t, name, req, to=10):
    c = n.create_client(t, name)
    if not c.wait_for_service(5): return None
    f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=to); return f.result()
for node in ('map_server', 'amcl'):
    for want, tid in ((1, 1), (2, 3)):               # unconfigured→configure, inactive→activate
        g = call(GetState, f'/{node}/get_state', GetState.Request(), 5)
        if g and g.current_state.id == want:
            q = ChangeState.Request(); q.transition.id = tid; call(ChangeState, f'/{node}/change_state', q)
    g = call(GetState, f'/{node}/get_state', GetState.Request(), 5); print(node, g and g.current_state.label, flush=True)
x, y, yaw = map(float, sys.argv[1:4])
pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1); p = PoseWithCovarianceStamped(); p.header.frame_id = 'map'
p.pose.pose.position.x, p.pose.pose.position.y = x, y; p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
p.pose.covariance[0] = p.pose.covariance[7] = .05; p.pose.covariance[35] = .03
t = time.time()
while time.time() - t < 2: pub.publish(p); rclpy.spin_once(n, timeout_sec=.5)
for _ in range(10):
    r = call(Trigger, '/lifecycle_manager_navigation/is_active', Trigger.Request(), 3)
    if r and r.success: break
    time.sleep(1)
print('nav2 active:', bool(r and r.success), flush=True)
