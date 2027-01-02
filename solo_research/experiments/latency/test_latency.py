"""ROS 통신 없이 계산만 시험한다.  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q"""
import json

import pytest

import analyze
import sysprobe
from bag_reader import Bag
from latency_core import Msg, match, sensor_loss, slowest, summary

CHECK = 'cmd_vel_smoothed → cmd_vel_checked'


# ---------- 계산 ----------
def test_repeated_stamp_uses_first():
    src = [Msg(1.00, 0.9), Msg(1.05, 0.9)]
    dst = [Msg(1.08, 0.9), Msg(1.60, 0.9)]
    assert match(src, dst) == [(1.00, pytest.approx(80.0))]


def test_unmatched_and_zero_stamp_are_left_out():
    assert match([Msg(1.0, 1.0)], [Msg(1.1, 2.0)]) == []
    assert match([Msg(1.0, 0.0)], [Msg(1.1, 0.0)]) == []      # 시각표를 안 채운 메시지


def test_summary():
    assert summary([]) is None
    s = summary([10.0, 20.0, 30.0])
    assert (s['n'], s['p50'], s['max']) == (3, 20.0, 30.0)


def test_sensor_loss():
    assert sensor_loss([Msg(t, t) for t in (0.1, .3, .5, 1.1, 1.3)]) == pytest.approx(2 / 7)
    assert sensor_loss([]) == 0.0
    assert sensor_loss([Msg(1, 5), Msg(2, 5), Msg(3, 5)]) == 0.0   # 시각표가 안 변함


def test_slowest():
    assert slowest([(1.0, 5.0), (2.0, 90.0), (3.0, 40.0)], 2) == [(2.0, 90.0), (3.0, 40.0)]


# ---------- 기록 분석 ----------
def chain_bag(delay, sim=False):
    t = [1 + i * 0.05 for i in range(40)]

    def at(d):
        return [Msg(x + d, x) for x in t]
    return Bag('b', sim, 1.0, {'cmd_vel_nav': at(0), 'cmd_vel_smoothed': at(.01), 'cmd_vel_checked': at(.01 + delay)})


def test_finds_worst_segment_and_missing_topic():
    r = analyze.analyze(chain_bag(.08))
    assert r['worst'] == CHECK
    assert r['segments']['cmd_vel_checked → cmd_vel'] is None
    assert r['sensors']['obstacle_cloud'] is None
    text = analyze.render(r)
    assert '없음' in text and CHECK in text


def test_slow_moment_in_another_segment_is_listed():
    bag = chain_bag(.005)                                       # 평소에는 앞 구간(10 ms)이 더 느리다
    checked = bag.topics['cmd_vel_checked']
    checked[7] = Msg(checked[7].arrival + .2, checked[7].stamp)
    r = analyze.analyze(bag)
    assert r['worst'] == 'cmd_vel_nav → cmd_vel_smoothed'
    assert r['slowest'][0][1:] == (pytest.approx(205.0), CHECK)


def test_odom_wait():
    bag = chain_bag(.03)                                        # 들어온 지 30 ms 뒤에 나간다
    bag.topics['odom'] = [Msg(m.arrival - .005, m.stamp) for m in bag.topics['cmd_vel_checked']]
    r = analyze.analyze(bag)
    assert r['odom_wait'] == (pytest.approx(25.0), pytest.approx(5.0))
    assert 'odom' in analyze.render(r)
    assert analyze.analyze(chain_bag(.03))['odom_wait'] is None


def test_empty_bag_still_renders():
    r = analyze.analyze(Bag('e', False, 0.0, {}))
    assert r['worst'] is None
    assert '없음' in analyze.render(r)


def test_sim_bag_hides_sensor_age():
    scan = {'scan': [Msg(1000 + i * .1, 1 + i * .1) for i in range(20)]}
    assert analyze.analyze(Bag('s', True, 1000.0, scan))['sensors']['scan']['age'] is None
    assert analyze.analyze(Bag('r', False, 1000.0, scan))['sensors']['scan']['age'] is not None


def test_compare():
    c = analyze.compare([chain_bag(.08)], [chain_bag(.03)])
    assert c[CHECK][0]['p50'] == pytest.approx(80.0)
    assert c[CHECK][1]['p50'] == pytest.approx(30.0)
    assert '없음' in analyze.render_compare(c)


def test_compare_refuses_sim_with_real():
    with pytest.raises(ValueError, match='시뮬레이션'):
        analyze.compare([chain_bag(.08)], [chain_bag(.03, sim=True)])


# ---------- 커널 수치 ----------
def test_parse_snmp():
    t = 'Ip: Forwarding ReasmFails\nIp: 1 3\nUdp: InErrors RcvbufErrors\nUdp: 9 7\n'
    assert sysprobe.parse_snmp(t) == (7, 3)


def test_join_sys():
    s = [{'t': 10.0, 'cpu': 20}, {'t': 11.0, 'cpu': 95}]
    assert analyze.join_sys([(11.2, 90.0), (50.0, 80.0)], s) == [s[1], None]
    assert analyze.join_sys([(11.2, 90.0)], []) == [None]


def test_sys_file_cut_in_the_middle(tmp_path):
    f = tmp_path / 's.jsonl'
    f.write_text(json.dumps({'t': 1.0}) + '\n{"t": 2.0, "cp')     # 전원이 꺼져 마지막 줄이 잘림
    assert analyze.load_sys(str(f)) == [{'t': 1.0}]


def test_render_says_when_no_kernel_record():
    assert '커널 기록 없음' in analyze.render(analyze.analyze(chain_bag(.08)), samples=[])
