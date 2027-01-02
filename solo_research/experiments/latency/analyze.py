"""주행 기록에서 반응이 늦은 구간과 순간을 찾는다.

  analyze.py <기록>...                          기록마다 분석
  analyze.py <기록> --sys <커널 기록.jsonl>      느린 순간의 커널 상태도 함께
  analyze.py --before <기록>... --after <기록>... 설정을 바꾸기 전과 후 비교
"""
import argparse
import json
import sys
from bisect import bisect_right

from bag_reader import CHAIN, SENSORS, read
from latency_core import match, sensor_loss, slowest, summary

# 이웃한 두 단계를 묶은 구간 세 개. 예: cmd_vel_nav → cmd_vel_smoothed
SEGMENTS = {f'{a} → {b}': (a, b) for a, b in zip(CHAIN, CHAIN[1:])}
FEW = 100               # 짝이 이보다 적으면 99% 값을 믿기 어렵다


# 구간마다 같은 명령끼리 짝지어 걸린 시간을 낸다
def segment_pairs(bag):
    return {name: match(bag.topics.get(a, []), bag.topics.get(b, [])) for name, (a, b) in SEGMENTS.items()}


# 센서 하나의 도착 간격, 빠진 비율, 나이(잰 때부터 도착까지)
def sensor_stats(bag, name):
    msgs = bag.topics.get(name)
    if not msgs:
        return None
    gaps = [(b.arrival - a.arrival) * 1e3 for a, b in zip(msgs, msgs[1:])]
    # 시뮬레이션의 시각표는 0초부터 세므로 도착 시각과 뺄 수 없다
    age = None if bag.sim else summary([(m.arrival - m.stamp) * 1e3 for m in msgs if m.stamp > 0])
    return {'n': len(msgs), 'gap': summary(gaps), 'loss': sensor_loss(msgs), 'age': age}


def since_odom(odom, msgs):
    """메시지마다 마지막 odom이 도착한 뒤 지난 시간의 중앙값 (ms)"""
    times = [m.arrival for m in odom]
    ms = [(m.arrival - times[i - 1]) * 1e3 for m in msgs if (i := bisect_right(times, m.arrival))]
    return summary(ms)['p50'] if ms else None


def odom_wait(bag):
    """(충돌 감시로 들어온 명령, 나간 명령)이 odom보다 얼마나 늦나. 나간 쪽만 0에 가까우면 odom을 기다린 것이다."""
    odom = bag.topics.get('odom', [])
    both = [since_odom(odom, bag.topics.get(name, [])) for name in ('cmd_vel_smoothed', 'cmd_vel_checked')]
    return None if None in both else tuple(both)


def analyze(bag):
    pairs = segment_pairs(bag)
    segments = {name: summary([ms for _, ms in p]) for name, p in pairs.items()}
    found = [name for name in segments if segments[name]]
    # 중앙값이 가장 큰 구간. 한 번 튄 값보다 늘 느린 곳을 찾는다
    worst = max(found, key=lambda name: segments[name]['p50']) if found else None
    return {'name': bag.name, 'sim': bag.sim, 'start': bag.start, 'segments': segments, 'worst': worst,
            'sensors': {name: sensor_stats(bag, name) for name in SENSORS},
            'odom_wait': odom_wait(bag),
            'slowest': slowest([(t, ms, name) for name, p in pairs.items() for t, ms in p])}


# 설정을 바꾸기 전과 후의 비교
def compare(before, after):
    """구간별 (전, 후). 묶음 안의 기록은 모두 합쳐 계산한다."""
    if len({bag.sim for bag in [*before, *after]}) > 1:
        raise ValueError('시뮬레이션과 실물 기록을 섞어 비교할 수 없음')

    def pooled(bags):
        every = [segment_pairs(bag) for bag in bags]
        return {name: summary([ms for p in every for _, ms in p[name]]) for name in SEGMENTS}
    a, b = pooled(before), pooled(after)
    return {name: (a[name], b[name]) for name in SEGMENTS}


# ---------- 커널 기록 ----------
def load_sys(path):
    """sysprobe.py가 남긴 파일. 중간에 잘린 줄은 건너뛴다."""
    samples = []
    with open(path) as f:
        for line in f:
            try:
                samples.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return samples


def join_sys(moments, samples):
    """느린 순간마다 1초 안의 가장 가까운 커널 기록을 붙인다."""
    out = []
    for t, *_ in moments:
        near = min(samples, key=lambda s: abs(s['t'] - t), default=None)
        out.append(near if near and abs(near['t'] - t) <= 1.0 else None)
    return out


# 커널 수치 한 줄. 압박(psi)은 CPU·메모리·디스크가 모자라 일이 멈춘 시간의 비율이다
def sys_text(s):
    if s is None:
        return '커널 기록 없음'
    text = (f"CPU {s['cpu']:.0f}%, 압박 cpu {s['psi_cpu']:.1f}% mem {s['psi_mem']:.1f}% io {s['psi_io']:.1f}%, "
            f"UDP 손실 {s['udp_drop']}, 조각 실패 {s['ip_frag_fail']}, 페이지 읽기 {s['majfault']}")
    waits = ', '.join(f'{k} {v:.2f} ms' for k, v in s['run_wait_ms'].items())
    return text + (f', 실행 대기 {waits}' if waits else '')


# ---------- 출력 ----------
def cells(s):
    if s is None:
        return '없음 | – | – | –'
    return f"{s['n']}{' (적음)' if s['n'] < FEW else ''} | {s['p50']:.1f} | {s['p99']:.1f} | {s['max']:.1f}"


# 기록 하나의 결과를 표로 쓴다
def render(r, samples=None):
    out = [f"## {r['name']} ({'시뮬레이션' if r['sim'] else '실물: /clock 없음'})", '',
           '| 명령 구간 | 짝 | 중앙값 ms | 99% ms | 최대 ms |', '|---|---|---|---|---|']
    out += [f"| {name}{' **← 가장 느림**' if name == r['worst'] else ''} | {cells(s)} |"
            for name, s in r['segments'].items()]
    out += ['', '| 센서 | 개수 | 도착 간격 중앙/99%/최대 ms | 손실 | 나이 중앙/99% ms (시계 차이 포함) |', '|---|---|---|---|---|']
    for name, s in r['sensors'].items():
        if s is None:
            out.append(f'| {name} | 없음 | – | – | – |')
            continue
        gap = '{p50:.0f} / {p99:.0f} / {max:.0f}'.format(**s['gap']) if s['gap'] else '–'
        age = '{p50:.0f} / {p99:.0f}'.format(**s['age']) if s['age'] else '–'
        out.append(f"| {name} | {s['n']} | {gap} | {100 * s['loss']:.1f}% | {age} |")
    if r['odom_wait']:
        out += ['', '충돌 감시와 odom: 마지막 odom이 온 뒤 명령이 들어온 때 {:.0f} ms, 나간 때 {:.0f} ms (중앙값)'.format(*r['odom_wait'])]
    if r['slowest']:
        out += ['', '가장 느린 순간 (모든 구간, 기록 시작부터의 초)']
        notes = [''] * len(r['slowest']) if samples is None else [' · ' + sys_text(s) for s in join_sys(r['slowest'], samples)]
        out += [f"- {t - r['start']:.1f}초: {ms:.0f} ms, {name}{note}" for (t, ms, name), note in zip(r['slowest'], notes)]
    return '\n'.join(out) + '\n'


# 전과 후의 표. 괄호 안은 줄거나 늘어난 ms
def render_compare(c):
    out = ['| 명령 구간 | 짝 전 → 후 | 중앙값 ms 전 → 후 | 99% ms 전 → 후 |', '|---|---|---|---|']
    for name, (a, b) in c.items():
        if a is None or b is None:
            out.append(f"| {name} | {a['n'] if a else '없음'} → {b['n'] if b else '없음'} | – | – |")
            continue
        out.append(f"| {name} | {a['n']} → {b['n']} | {a['p50']:.1f} → {b['p50']:.1f} ({b['p50'] - a['p50']:+.1f}) | "
                   f"{a['p99']:.1f} → {b['p99']:.1f} ({b['p99'] - a['p99']:+.1f}) |")
    return '\n'.join(out) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='*', help='rosbag 폴더')
    parser.add_argument('--sys', help='sysprobe.py가 남긴 파일')
    parser.add_argument('--before', nargs='+', default=[])
    parser.add_argument('--after', nargs='+', default=[])
    parser.add_argument('--md', help='결과를 저장할 파일')
    args = parser.parse_args(argv)
    if bool(args.before) != bool(args.after) or not (args.bags or args.before):
        parser.error('기록을 넣거나, --before와 --after를 함께 쓴다')

    samples = load_sys(args.sys) if args.sys else None
    parts = [render(analyze(read(path)), samples) for path in args.bags]
    if args.before:
        try:
            parts.append(render_compare(compare([read(p) for p in args.before], [read(p) for p in args.after])))
        except ValueError as error:
            sys.exit(str(error))
    text = '\n'.join(parts)
    print(text)
    if args.md:
        with open(args.md, 'w') as f:
            f.write(text)


if __name__ == '__main__':
    main()
