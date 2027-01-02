"""rosbag에서 분석에 쓰는 토픽의 시각만 읽는다. 기록은 고치지 않는다."""
import os
from typing import NamedTuple

from latency_core import Msg

CHAIN = ['cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel_checked', 'cmd_vel']   # 속도 명령이 지나는 순서
SENSORS = ['scan', 'odom', 'obstacle_cloud']


class Bag(NamedTuple):
    name: str
    sim: bool           # /clock이 있으면 시뮬레이션
    start: float        # 기록 시작 (유닉스 초)
    topics: dict        # 네임스페이스를 뺀 토픽 이름 → [Msg]


# 기록 하나 → Bag. 영상처럼 큰 토픽은 읽지 않아 빠르다
def read(path):
    import rosbag2_py                                           # 계산 시험은 ROS 없이 돌 수 있게 여기서 부른다
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    path = os.path.abspath(os.path.expanduser(path))
    info = rosbag2_py.Info().read_metadata(path, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('', ''))

    names, robots = {}, set()                                   # 전체 이름 → 짧은 이름
    for t in reader.get_all_topics_and_types():
        space, _, short = t.name.rpartition('/')
        if short in CHAIN + SENSORS and space.count('/') <= 1:  # /robot4/scan은 되고 /robot4/a/scan은 안 된다
            names[t.name] = (short, get_message(t.type))
            robots.add(space)
    if len(robots) > 1:
        raise ValueError(f'{path}: 로봇이 여러 대 들어 있음 {sorted(robots)}. 한 대씩 기록한 것만 분석한다')

    sim = any(t.topic_metadata.name == '/clock' and t.message_count > 0 for t in info.topics_with_message_count)
    topics = {}
    if names:                                                   # 빈 필터는 '모두 읽기'라는 뜻이 된다
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(names)))
        while reader.has_next():
            name, data, t = reader.read_next()
            # 내용은 버리고 시각 두 개(메시지 안의 시각, 도착한 시각)만 남긴다
            short, kind = names[name]
            stamp = deserialize_message(data, kind).header.stamp
            topics.setdefault(short, []).append(Msg(t * 1e-9, stamp.sec + stamp.nanosec * 1e-9))
    return Bag(os.path.basename(path), sim, info.starting_time.nanoseconds * 1e-9, topics)
