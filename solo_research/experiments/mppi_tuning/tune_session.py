"""한 블록을 달린다. tune.py가 부른다. 재는 방법이 같도록 ../nav2_plugins/session.py를 그대로 쓰고,
MPPI 값 바꾸기, 막대, rosbag 기록만 끼워 넣는다. session.py에서 바꿀 곳을 못 찾으면 바로 멈춘다.

사용: tune_session.py mppi <블록> <결과 CSV> <묶음,묶음,...> <상황,상황,...>
"""
import atexit
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
STUDY = os.path.join(HERE, '..', 'nav2_plugins')
sys.path[:0] = [HERE, STUDY]
import arena        # noqa: E402
import gap_stage    # noqa: E402

PLUGIN = os.environ.get('MPPI_PLUGIN', 'MPPI_s2a5')    # 본선 1위. 이 플러그인의 값을 실행 중에 바꾼다
# 주행마다 기록할 토픽. 나중에 read_bag.py가 이 기록으로 다시 잰다
TOPICS = ('scan odom tf tf_static map amcl_pose plan sim_ground_truth_pose cmd_vel_nav cmd_vel_smoothed cmd_vel '
          'collision_monitor_state hazard_detection behavior_tree_log local_costmap/costmap local_costmap/published_footprint '
          'navigate_to_pose/_action/status navigate_to_pose/_action/feedback trajectories transformed_global_plan').split()

# session.py에서 바꿔 끼울 곳: (원래 글, 바꿀 글). 차례로
#   막대를 벽처럼 거리 계산에 넣기 / 막대 만들기 / 막대 놓기 / 상황 목록 바꾸기 / 값 바꾸기 / 기록 시작 / 기록 끝
# ★ session.py의 그 줄을 고치면 여기도 함께 고쳐야 한다. 안 맞으면 source()에서 멈춘다
CHANGE = [
    ("r = WALLS if not c['box'] else", "r = np.vstack([WALLS, c['bar']]) if c.get('bar') else WALLS if not c['box'] else"),
    ("\nmake('person',", "\nfor _s in BARS: make('bar_' + _s, f'<box><size>{gap_stage.WIDTH[_s]} {gap_stage.THICK} 0.5</size></box>', 'false')\nmake('person',"),
    ("        put('box', *(k['box']", "        for _s in BARS: put('bar_' + _s, *(k['bar'][:2] if _s == scene else arena.AWAY['bar_' + _s]), z=.26)\n        put('box', *(k['box']"),
    ("else arena.SCENES):", "else SCENES):"),
    ("sel.publish(String(data=c))", "sel.publish(String(data=tune.plugin(c))); tune.apply(call, c)"),
    ("w0, c0 = time.time(), cpu(); status,", "bag = tune.Bag(OUT, c, scene, BLOCK); w0, c0 = time.time(), cpu(); status,"),
    ("cpu() - c0; walk(0.);", "cpu() - c0; walk(0.); sim_wait(.5); bag.stop();"),
]


# 조정 묶음 목록 (sets.yaml). 묶음에는 base와 다른 값만 적혀 있다
def load_sets():
    with open(os.path.join(HERE, 'sets.yaml'), encoding='utf8') as page:
        return {name: values or {} for name, values in yaml.safe_load(page).items()}


def base_values():
    """본선에서 쓴 MPPI 값을 한 겹으로 편다. {'CostCritic.cost_weight': 3.81, ...}"""
    with open(os.path.join(STUDY, 'params', 'nav2.yaml'), encoding='utf8') as page:
        values = yaml.safe_load(page)['controller_server']['ros__parameters']['MPPI_s2a5']
    out = {}
    for key, value in values.items():
        if isinstance(value, dict):
            out.update({f'{key}.{k}': v for k, v in value.items()})
        else:
            out[key] = value
    return dict(out, open_loop=False)       # 파일에 없으면 기본값 false


def full_set(name, sets, base):
    """묶음 하나의 값. 어느 묶음이든 한 번이라도 바꾸는 값은 모두 적어, 앞 묶음의 값이 남지 않게 한다."""
    touched = sorted({key for values in sets.values() for key in values})
    out = {}
    for key in touched:
        if key not in base:
            raise SystemExit(f'sets.yaml: 없는 값 {key}')
        # 묶음에 적힌 값이 있으면 그것, 없으면 본선 값
        out[key] = sets[name].get(key, base[key])
        # ROS 파라미터는 종류가 다르면(5와 5.0) 거절한다. 미리 알려 준다
        if type(out[key]) is not type(base[key]):
            raise SystemExit(f'sets.yaml: {key}의 종류가 다름. {base[key]!r}처럼 써야 함')
    return out


class Tune:
    """값을 바꾸고, 정말 바뀌었는지 되읽는다."""

    def __init__(self):
        self.sets, self.base = load_sets(), base_values()

    # 묶음 이름이 shim으로 시작하면 먼저 제자리에서 도는 플러그인을 쓴다
    def plugin(self, name):
        return 'MPPI_shim' if name.startswith('shim') else PLUGIN

    def apply(self, call, name):
        from rcl_interfaces.srv import GetParameters, SetParameters
        from rclpy.parameter import Parameter
        values = full_set(name, self.sets, self.base)
        if not values:
            return
        # 1) 값을 넣는다
        wanted = [Parameter(f'{self.plugin(name)}.{key}', value=value).to_parameter_msg() for key, value in values.items()]
        answer = call(SetParameters, 'controller_server/set_parameters', SetParameters.Request(parameters=wanted))
        if answer is None or not all(r.successful for r in answer.results):
            raise SystemExit(f'값을 바꾸지 못함: {name}')
        # 2) 되읽어 같은지 본다. 안 바뀐 채로 달리면 결과 전체를 못 쓴다
        read = call(GetParameters, 'controller_server/get_parameters', GetParameters.Request(names=[p.name for p in wanted]))
        if read is None or [p.value for p in wanted] != list(read.values):
            raise SystemExit(f'값이 바뀌지 않음: {name}')

    class Bag:
        """주행 하나를 rosbag 하나로 남긴다. 쓴 값도 함께 적는다."""

        def __init__(self, out, name, scene, block):
            self.folder = os.path.join(os.path.dirname(out), 'bags', f'{name}_{scene}_{block}')
            if os.path.exists(self.folder):     # 결과가 남지 않은(중간에 끊긴) 기록이다. 지우지 않고 옆으로 옮긴다
                os.rename(self.folder, f'{self.folder}_끊김_{int(time.time())}')
            os.makedirs(os.path.dirname(self.folder), exist_ok=True)
            self.log = open(self.folder + '.log', 'w', encoding='utf8')
            command = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast', '--include-hidden-topics', '-o', self.folder,
                       '--topics', '/clock', *(f'/robot4/{topic}' for topic in TOPICS)]
            self.process = subprocess.Popen(command, stdout=self.log, stderr=self.log, start_new_session=True)
            atexit.register(self.stop)
            # 기록이 준비된 뒤에 출발해야 앞부분이 빠지지 않는다
            end = time.time() + 15
            while time.time() < end and 'All requested topics are subscribed' not in open(self.folder + '.log', encoding='utf8').read() and self.process.poll() is None:
                if time.time() > end - 11 and 'Recording' in open(self.folder + '.log', encoding='utf8').read():
                    break                       # trajectories처럼 지금은 안 나오는 토픽이 있어도 4초 뒤에는 출발한다
                time.sleep(0.2)
            if self.process.poll() is not None:
                raise SystemExit('rosbag 기록이 시작되지 않음: ' + self.folder)
            # 무슨 값으로 달렸는지 기록 옆에 남긴다
            tune = Tune()
            with open(self.folder + '.json', 'w', encoding='utf8') as page:
                json.dump(dict(set=name, scene=str(scene), block=block, plugin=PLUGIN, values=dict(tune.base, **tune.sets[name])), page, ensure_ascii=False, indent=1)

        def stop(self):
            if self.process.poll() is None:
                # SIGINT로 끝내야 rosbag이 파일을 온전히 닫는다
                os.killpg(self.process.pid, signal.SIGINT)
                try:
                    self.process.wait(20)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
            self.log.close()


# session.py의 글을 읽어 CHANGE대로 바꾼 것. 바꿀 곳이 정확히 한 군데가 아니면 멈춘다
def source():
    with open(os.path.join(STUDY, 'session.py'), encoding='utf8') as page:
        text = page.read()
    for old, new in CHANGE:
        assert text.count(old) == 1, f'session.py에서 바꿀 곳을 못 찾음: {old!r}'
        text = text.replace(old, new)
    return text


def near(block):
    """가까운 목표 (0.7~1.8 m). 출발 방향과 도착 방향은 아무렇게나. 실물 3번 목표에서 빙빙 돈 상황 (2026-12-31)"""
    # 난수의 씨앗에 블록 번호를 넣어, 같은 블록이면 언제나 같은 조건이 나온다
    g = np.random.default_rng([2029, block])
    while True:
        start, goal = g.uniform((0.7, 0.8), (2.3, 3.6)), g.uniform((0.7, 0.8), (2.3, 3.6))
        if 0.7 < math.dist(start, goal) < 1.8:
            return dict(dir=0, box=None, person=None, start=(*map(float, start), float(g.uniform(-math.pi, math.pi))), goal=(*map(float, goal), float(g.uniform(-math.pi, math.pi))))


def condition(scene, block):
    """T1~T4는 본선, G1~G5는 가림 단계와 같은 규칙으로 조건을 만든다."""
    if scene == 'N1':
        return near(block)
    if scene in gap_stage.SCENES:
        return gap_stage.condition(scene, block)
    return ORIGINAL(scene, block)


ORIGINAL = arena.condition

if __name__ == '__main__':
    scenes = tuple(sys.argv[5].split(','))
    # 조건을 만드는 함수를 이 파일의 것으로 바꿔 끼운 뒤, 바꾼 session.py를 그대로 실행한다
    arena.condition = condition
    arena.AWAY.update(gap_stage.AWAY)
    exec(compile(source(), os.path.join(STUDY, 'session.py'), 'exec'),
         {'__name__': '__main__', '__file__': os.path.join(STUDY, 'session.py'), 'gap_stage': gap_stage, 'tune': Tune(), 'PLUGIN': PLUGIN,
          'SCENES': scenes, 'BARS': [s for s in scenes if s in gap_stage.WIDTH]})
