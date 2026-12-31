"""지도, 위치 추정, Nav2 노드를 차례로 켠다. 답을 놓쳐도 될 때까지 다시 시도한다. 로봇은 움직이지 않는다.

  /usr/bin/python3 up.py [로봇 이름, 기본 robot4]

mppi.launch.py가 스스로 부른다. 켜지다 멈춘 것 같을 때 손으로 한 번 더 실행해도 된다.
"""
import sys
import time

import rclpy
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.utilities import remove_ros_args

FIRST = ['map_server', 'amcl']
THEN = ['controller_server', 'planner_server', 'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator']
CONFIGURE, ACTIVATE = 1, 3


def main():
    rclpy.init()
    args = remove_ros_args(sys.argv)[1:]
    robot = (args[0] if args else 'robot4').strip('/')
    node = rclpy.create_node('mppi_up', namespace=robot)

    def ask(kind, name, request, seconds):
        client = node.create_client(kind, name)
        try:
            if not client.wait_for_service(3.0):
                return None
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
            return future.result() if future.done() else None
        finally:
            node.destroy_client(client)

    def state(name):
        answer = ask(GetState, name + '/get_state', GetState.Request(), 3.0)
        return answer.current_state.label if answer else None

    def bring_up(names, hint):
        left, told = list(names), 0.0
        while left:
            for name in list(left):
                now = state(name)
                if now == 'active':
                    print('켜짐:', name, flush=True)
                    left.remove(name)
                    continue
                if now in ('unconfigured', 'inactive'):
                    request = ChangeState.Request()
                    request.transition.id = CONFIGURE if now == 'unconfigured' else ACTIVATE
                    ask(ChangeState, name + '/change_state', request, 8.0)
                break                       # 앞의 노드가 켜져야 다음으로 간다
            if left and time.monotonic() - told > 10:
                told = time.monotonic()
                print(f'기다리는 중: {left[0]} ({state(left[0]) or "답 없음"}). {hint}', flush=True)
            time.sleep(0.3)

    try:
        bring_up(FIRST, '')
        print('★ 지도와 위치 추정이 켜짐. 도크에서 내린 뒤 RViz의 2D Pose Estimate로 처음 위치를 넣으세요', flush=True)
        bring_up(THEN, '처음 위치를 넣었는지, 도크에서 내려 LiDAR가 도는지 확인')
        print('★ 모두 켜짐. drive.py로 달릴 수 있음', flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
