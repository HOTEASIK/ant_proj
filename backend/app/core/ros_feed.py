"""로봇이 보내는 맵 위의 위치, 속도, 도킹 여부, 카메라 영상을 받는 곳. 가장 최근 값만 메모리에 두고 DB에는 저장하지 않는다.

DB turtle_status의 name이 로봇의 ROS 이름이다. robot4라면 /robot4/amcl_pose, /robot4/odom, /robot4/dock_status, /robot4/{CAMERA_TOPIC}을 받는다.
운반 노드(carry)가 도는 동안에는 AMCL이 꺼져 amcl_pose가 나오지 않으므로, carry가 보내는 /robot4/pose_estimate도 받는다.
ROS가 없는 PC에서도 서버는 켜진다. 그때는 위치와 영상만 비어 있다.
"""
import logging
import math
import threading
import time
from collections import Counter

from .config import CAMERA_TOPIC, ROS_FEED

log = logging.getLogger("uvicorn.error")

poses: dict[str, dict] = {}  # 이름 → {"pos_x", "pos_y", "pos_yaw"} (맵 좌표, m와 rad)
frames: dict[str, tuple[float, bytes]] = {}  # 이름 → (받은 시각, 사진 한 장)
motions: dict[str, tuple[float, float]] = {}  # 이름 → (속도를 받은 시각, 마지막으로 움직인 시각)
docks: dict[str, tuple[float, bool]] = {}  # 이름 → (받은 시각, 도킹 중이면 True)
estimated: dict[str, float] = {}  # 이름 → pose_estimate를 마지막으로 받은 시각. amcl_pose를 쓰는 중이면 없다
connected: set[str] = set()  # 지금 위치를 보내고 있는 로봇
viewers: Counter = Counter()  # 이름 → 카메라를 보고 있는 화면 수. 보는 사람이 없으면 영상을 받지 않는다
_context = None

MOVING_SPEED = 0.02  # m/s. 이보다 빠르면 움직이는 것으로 본다
MOVING_TURN = 0.05   # rad/s. 제자리에서 도는 것도 움직이는 것으로 본다
MOVING_HOLD_SEC = 1  # 잠깐 멈칫할 때 글자가 깜빡이지 않게 이 시간 동안은 움직이는 것으로 본다
QUIET_SEC = 5        # 이 시간 동안 새 값이 없으면 모르는 것으로 본다


def moving(name: str) -> bool | None:
    """로봇이 지금 움직이는지. 속도가 들어오지 않으면 None"""
    received, moved = motions.get(name, (-math.inf, -math.inf))
    now = time.monotonic()
    return None if now - received > QUIET_SEC else now - moved < MOVING_HOLD_SEC


def docked(name: str) -> bool | None:
    """로봇이 도킹 중인지. 도킹 상태가 들어오지 않으면 None"""
    received, value = docks.get(name, (-math.inf, False))
    return None if time.monotonic() - received > QUIET_SEC else value


def start(names: list[str]) -> None:
    """ROS 구독을 별도 스레드에서 시작한다. names: 로봇 이름 목록. ROS가 없으면 경고만 남기고 넘어간다."""
    if not ROS_FEED:
        return
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
    except ImportError:
        log.warning("ROS를 찾지 못해 로봇 위치와 카메라 없이 시작합니다. ROS를 켠 터미널에서 서버를 실행하세요")
        return
    global _context
    _context = rclpy.Context()
    # Ctrl+C는 웹 서버가 처리한다
    rclpy.init(context=_context, signal_handler_options=SignalHandlerOptions.NO)
    threading.Thread(target=_run, args=(names,), daemon=True, name="ros_feed").start()


def stop() -> None:
    """서버가 꺼질 때 ROS 연결을 닫는다. 그러면 _run도 끝난다."""
    if _context is not None:
        _context.try_shutdown()


def _run(names: list[str]) -> None:
    """별도 스레드에서 도는 ROS 노드. 로봇마다 위치를 구독하고 0.5초마다 check를 부른다."""
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    try:
        from irobot_create_msgs.msg import DockStatus
    except ImportError:
        DockStatus = None
        log.warning("irobot_create_msgs가 없어 도킹 여부 없이 시작합니다")

    node = Node("turtle_web_server", context=_context)
    # 로봇이 가만히 있으면 amcl_pose가 새로 나오지 않으므로, 마지막에 보낸 값도 받는다
    last_one = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cameras = {}

    def save_pose(name, pose):
        """방향(쿼터니언)을 각도로 바꿔 poses에 둔다."""
        p, q = pose.position, pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        poses[name] = {"pos_x": p.x, "pos_y": p.y, "pos_yaw": yaw}

    def estimating(name):
        """carry가 지금 위치를 보내고 있는지"""
        return time.monotonic() - estimated.get(name, -math.inf) < QUIET_SEC

    def on_amcl(name, message):
        """AMCL 위치. carry가 위치를 보내는 동안에는 쓰지 않는다 (두 위치가 번갈아 보이지 않게)."""
        if not estimating(name):
            estimated.pop(name, None)
            save_pose(name, message.pose.pose)

    def on_estimate(name, message):
        """carry가 계산한 위치. 맵 좌표일 때만 쓴다."""
        if message.header.frame_id.lstrip("/") == "map":
            estimated[name] = time.monotonic()
            save_pose(name, message.pose)

    def on_odom(name, message):
        """속도를 받아 움직인 시각을 motions에 둔다."""
        now, speed = time.monotonic(), message.twist.twist
        is_moving = abs(speed.linear.x) > MOVING_SPEED or abs(speed.angular.z) > MOVING_TURN
        motions[name] = (now, now if is_moving else motions.get(name, (0, -math.inf))[1])

    def on_dock(name, message):
        """도킹 여부를 받은 시각과 함께 docks에 둔다."""
        docks[name] = (time.monotonic(), message.is_docked)

    def on_frame(name, message):
        """카메라 사진을 받은 시각과 함께 frames에 둔다."""
        frames[name] = (time.monotonic(), bytes(message.data))

    def check():
        """로봇이 위치를 보내는 중인지 보고, 카메라는 보는 화면이 있을 때만 구독한다."""
        for name in names:
            # AMCL은 가만히 있으면 새 값을 안 보내므로 노드가 있는지로 보고, carry는 계속 보내므로 받은 시각으로 본다
            sending = estimating(name) if name in estimated else node.count_publishers(f"/{name}/amcl_pose") > 0
            (connected.add if sending else connected.discard)(name)
            if viewers[name] > 0 and name not in cameras:
                cameras[name] = node.create_subscription(
                    CompressedImage, f"/{name}/{CAMERA_TOPIC}", lambda m, n=name: on_frame(n, m), qos_profile_sensor_data)
            elif viewers[name] <= 0 and name in cameras:
                node.destroy_subscription(cameras.pop(name))

    for name in names:
        node.create_subscription(PoseWithCovarianceStamped, f"/{name}/amcl_pose",
                                 lambda m, n=name: on_amcl(n, m), last_one)
        node.create_subscription(PoseStamped, f"/{name}/pose_estimate",
                                 lambda m, n=name: on_estimate(n, m), qos_profile_sensor_data)
        node.create_subscription(Odometry, f"/{name}/odom", lambda m, n=name: on_odom(n, m), qos_profile_sensor_data)
        if DockStatus:
            node.create_subscription(DockStatus, f"/{name}/dock_status", lambda m, n=name: on_dock(n, m), qos_profile_sensor_data)
    node.create_timer(0.5, check)
    executor = SingleThreadedExecutor(context=_context)
    executor.add_node(node)
    log.info("로봇 위치와 카메라 받기 시작: %s", ", ".join(names))
    try:
        executor.spin()
    except ExternalShutdownException:
        pass  # 서버를 끈 것
    except Exception:
        log.exception("로봇 위치와 카메라 받기가 멈췄습니다. 서버를 다시 켜세요")
