"""정지 담당자의 터미널. 여기서 Ctrl+C를 누르면 로봇이 멈추고 잠긴다. 로봇을 움직이는 기능은 없다.

  /usr/bin/python3 stop_guard.py --robot robot4

drive.py --guard로 달리면 이 프로그램이 켜져 있어야만 출발한다. 달리는 중 이 터미널을 닫거나 통신이 1초 끊겨도 멈춘다.
"""
import argparse
import signal
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Header
from std_srvs.srv import Trigger


# 흐름: 살아 있다는 신호를 0.2초마다 보냄 → Ctrl+C를 기다림 → 정지 요청을 답이 올 때까지 보냄
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot', default='robot4')
    robot = parser.parse_args().robot.strip('/')
    # pressed: 정지를 눌렀나. seen: 마지막으로 본 잠금 상태 (바뀔 때만 화면에 쓴다)
    pressed, seen = threading.Event(), {'locked': None}
    # ROS가 Ctrl+C를 먼저 가로채 통신을 끊으면 정지 요청을 보낼 수 없다. 그래서 신호를 우리가 받는다
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = rclpy.create_node('stop_guard', namespace=robot)
    for name in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):         # SIGHUP: 터미널 창을 닫음
        signal.signal(name, lambda *_: pressed.set())
    # drive.py --guard가 이 신호를 본다. 1초 끊기면 주행을 멈춘다
    alive = node.create_publisher(Header, 'safety/guard', qos_profile_sensor_data)
    # 정지 잠금 노드(safety_lock)의 정지 서비스
    stop = node.create_client(Trigger, 'safety/stop')

    # 잠금이 걸리거나 풀릴 때마다 시각과 함께 알린다
    def on_lock(msg):
        if msg.data != seen['locked']:
            seen['locked'] = msg.data
            print(time.strftime('%H:%M:%S'), '잠김 (멈춤)' if msg.data else '★ 풀림. 로봇이 움직일 수 있음. 멈추려면 Ctrl+C', flush=True)
    # TRANSIENT_LOCAL: 늦게 켜도 마지막 잠금 상태를 바로 받는다
    node.create_subscription(Bool, 'safety/locked', on_lock, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    # 정지를 누르면 신호도 끊는다. 아래 요청이 닿지 않아도 drive.py가 스스로 멈춘다 (두 번째 안전장치)
    node.create_timer(0.2, lambda: None if pressed.is_set() else alive.publish(Header(stamp=node.get_clock().now().to_msg())))

    # 통신은 다른 스레드에서 돈다. 아래에서 기다리는 동안에도 신호가 계속 나간다
    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
    threading.Thread(target=spin, daemon=True).start()
    print(f'/{robot} 정지 담당. 정지 잠금을 찾는 중', flush=True)
    # 정지 잠금을 찾을 때까지 0.5초마다 본다. 찾으면 Ctrl+C까지 기다린다
    while not pressed.wait(0.5):
        if stop.service_is_ready():
            print('준비됨. 언제든 Ctrl+C를 누르면 멈춥니다', flush=True)
            pressed.wait()
    began, done = time.monotonic(), False
    while time.monotonic() - began < 5.0 and not done:                  # 답이 올 때까지 되풀이해 보낸다
        if stop.service_is_ready():
            # 요청을 보내고 0.5초 기다린다. 답이 없으면 5초 동안 다시 보낸다
            answer, end = stop.call_async(Trigger.Request()), time.monotonic() + 0.5
            while time.monotonic() < end and not answer.done():
                time.sleep(0.01)
            done = answer.done() and answer.result() is not None and answer.result().success
        else:
            time.sleep(0.05)
    try:
        print(f'멈춤 요청 완료 ({time.monotonic() - began:.2f}초). 로봇이 섰는지 눈으로 확인하세요' if done else '★★ 정지 답이 없음. 로봇의 전원 버튼이나 손으로 멈추세요', flush=True)
    except OSError:                                                     # 터미널이 이미 닫힘
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
