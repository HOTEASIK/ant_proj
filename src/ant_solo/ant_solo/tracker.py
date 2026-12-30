"""tracker 노드 (스크립트 3, A3). 경로를 따라갈 속도를 1초에 20번 보낸다.

받는 것: tracker/plan (경로), tracker/command (달려라/멈춰라), tf (지금 위치)
보내는 것: cmd_vel_nav (속도), tracker/status (경로와의 차이)

drive.py가 시킬 때만 속도를 보낸다. 다른 노드가 cmd_vel_nav를 쓰는 동안에는 조용히 있는다.
"""
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from ant_interfaces.msg import FleetPlan, TrackCommand, TrackStatus

from .params import from_node
from .ros_util import sec, to_plan, yaw_of
from .tracker_core import Clock, command, errors

PERIOD_S = 0.05     # 계산 간격 (20 Hz)
MAX_STEP_S = 0.2    # 계산이 밀려도 한 번에 이보다 많이 시각을 넘기지 않는다


class Tracker(Node):
    def __init__(self):
        super().__init__('tracker')
        self.p = from_node(self)

        self.plan = None            # 따라갈 경로
        self.command = None         # drive.py의 마지막 지시
        self.command_time = -1e9    # 지시를 받은 시각
        self.path_clock = Clock()   # 경로 안의 시각
        self.last_time = None
        self.sending = False        # 지금 속도를 보내는 중인가

        # TF: 지도에서 로봇이 어디 있는지 알려 준다 (map → base_link)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 발행
        self.velocity_pub = self.create_publisher(TwistStamped, 'cmd_vel_nav', 10)
        self.status_pub = self.create_publisher(TrackStatus, 'tracker/status', 10)

        # 구독
        self.create_subscription(FleetPlan, 'tracker/plan', self.plan_callback, 1)
        self.create_subscription(TrackCommand, 'tracker/command', self.command_callback, 1)

        self.timer = self.create_timer(PERIOD_S, self.timer_callback)
        self.get_logger().info('tracker를 시작했습니다.')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def plan_callback(self, msg):
        """새 경로를 받으면 경로의 시각을 0부터 다시 센다."""
        self.plan = to_plan(msg)
        self.path_clock = Clock()

    def command_callback(self, msg):
        self.command = msg
        self.command_time = self.now()

    def send_velocity(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.velocity_pub.publish(msg)

    def is_active(self, now):
        """지금 달려도 되는가. drive.py가 0.5초 넘게 조용하면 멈춘다."""
        if self.command is None or self.plan is None or not self.command.active:
            return False
        if now - self.command_time > self.p.track_timeout_s:
            return False
        return self.plan.plan_id == self.command.plan_id  # 옛 경로에 대한 지시는 듣지 않는다

    def timer_callback(self):
        now = self.now()
        dt = 0.0
        if self.last_time is not None:
            dt = min(max(now - self.last_time, 0.0), MAX_STEP_S)
        self.last_time = now

        if not self.is_active(now):
            # 끝날 때 0을 한 번 보내고, 그 뒤로는 보내지 않는다
            if self.sending:
                self.send_velocity(0, 0)
                self.sending = False
            return
        self.sending = True
        ratio = float(self.command.ratio)

        # 1) 지금 위치를 읽는다. 모르거나 오래된 값이면 멈춘다
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            self.send_velocity(0, 0)
            return
        pose_time = sec(tf.header.stamp)
        if now - pose_time > self.p.pose_timeout_s:
            self.send_velocity(0, 0)
            return
        position = tf.transform.translation
        pose = (position.x, position.y, yaw_of(tf.transform.rotation))

        # 2) 위치를 잰 그 시각에 있어야 했던 자세와 비교한다
        #    지금 시각과 비교하면, 늦게 온 만큼 뒤처진 것으로 잘못 본다
        delay = max(0.0, now - pose_time) * ratio
        ref = self.plan.ref(max(0.0, self.path_clock.t - delay))
        e_x, e_y, e_yaw = errors(pose, ref)
        self.path_clock.step(dt, ratio, e_x, self.p)

        # 3) 속도를 계산해 보낸다
        if ratio > 0:
            v, w = command(pose, ref, ratio, self.p)
        else:
            v, w = 0, 0
        self.send_velocity(v, w)

        # 4) 얼마나 벗어났는지 drive.py에 알린다
        path_time = self.path_clock.t
        self.status_pub.publish(TrackStatus(
            header=tf.header, plan_id=self.plan.plan_id, t=path_time,
            e_x=e_x, e_y=e_y, e_yaw=e_yaw, finished=path_time >= self.plan.duration))


def main(args=None):
    rclpy.init(args=args)
    node = Tracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C로 끄는 것은 정상이다


if __name__ == '__main__':
    main()
