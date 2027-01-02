"""실행: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest test_profile_report.py"""
import random

from perfmon import name_of
from profile_report import hottest, processes, short, stacks, tree

TEXT = '''controller_serv 101
\t    7f01 mppi::CriticManager::evalTrajectoriesScores(mppi::CriticData&) const+0x1a (/opt/ros/jazzy/lib/libmppi_controller.so)
\t    7f02 [unknown] (/opt/ros/jazzy/lib/libcontroller_server_core.so)
\t    7f03 [unknown] (/opt/ros/jazzy/lib/libcontroller_server_core.so)

Isolated Web Co  102
\t    7f04 poll (/usr/lib/x86_64-linux-gnu/libc.so.6)

controller_serv 101
\t    7f05 std::vector<float, std::allocator<float> >::size() const (/opt/ros/jazzy/lib/libmppi_controller.so)
'''


def test_stacks_outer_first():
    found = list(stacks(TEXT.splitlines()))
    assert [(s[0], s[1], len(s[2])) for s in found] == [('101', 'controller_serv', 3), ('102', 'Isolated Web Co', 1), ('101', 'controller_serv', 1)]
    assert found[0][2][-1] == ('mppi::CriticManager::evalTrajectoriesScores', 'libmppi_controller.so')


def test_tree_counts_and_names():
    root = tree(list(stacks(TEXT.splitlines())), {'101': 'controller_server'})
    assert root['v'] == 3 and [(c['n'], c['v']) for c in root['c']] == [('controller_server', 2), ('Isolated Web Co', 1)]
    inner = next(c for c in root['c'][0]['c'] if c['n'].startswith('['))
    assert inner['g'] == 'nav' and inner['c'][0]['n'].startswith('mppi::')      # 이름 모르는 두 칸은 하나로


def test_children_never_wider_than_parent():
    random.seed(1)
    samples = [('1', 'x', [(random.choice('ab['), 'lib') for _ in range(random.randint(0, 6))]) for _ in range(500)]
    todo = [tree(samples, {})]
    while todo:
        one = todo.pop()
        assert sum(c['v'] for c in one['c']) <= one['v']
        todo += one['c']


def test_self_time_is_innermost():
    assert hottest(list(stacks(TEXT.splitlines())))[0][2] == 100 / 3


def test_short_and_names():
    assert short('std::vector<float, std::allocator<float> >::size() const') == 'std::vector::size'
    assert short('a::operator<<(int)').startswith('a::operator')
    assert name_of(['/x/amcl', '--ros-args', '-r', '__node:=amcl']) == 'amcl'
    assert name_of(['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'launch']) == 'ros2 launch'


def test_missing_process_counts_as_zero():
    full = dict(cpu=10.0, sys=2.0, mb=5.0, gpu=0.0, gpu_mb=0.0)
    assert processes([{'proc': {'a': full}}, {'proc': {}}])[0]['cpu'] == 5.0
