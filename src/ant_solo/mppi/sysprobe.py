"""주행 중 커널 수치를 1초마다 파일에 남긴다. 읽기만 하고 설정은 바꾸지 않는다. 표준 라이브러리만 쓴다.

  sysprobe.py <결과.jsonl> [프로세스 이름 조각 ...]      끝내기: Ctrl+C
  예: sysprobe.py ~/bags/M001.jsonl collision_monitor velocity_smoother tracker
"""
import glob
import json
import os
import sys
import time

# 재는 간격 (초)
PERIOD_S = 1.0
RESCAN = 10             # 프로세스를 다시 찾는 간격 (번)


# /proc의 파일을 읽는다. 없으면 빈 글자
def text_of(path):
    try:
        with open(path) as f:
            return f.read()
    except OSError:     # 그사이 끝난 프로세스, 없는 기능
        return ''


def parse_snmp(text):
    """(UDP 받기 버퍼 손실, IP 조각 맞추기 실패)"""
    # 같은 이름의 줄이 두 번 나온다. 첫 줄은 항목 이름, 둘째 줄은 값이다
    rows, found = {}, {}
    for line in text.splitlines():
        kind, _, rest = line.partition(':')
        if kind in rows:
            found[kind] = dict(zip(rows[kind], rest.split()))
        else:
            rows[kind] = rest.split()
    return int(found.get('Udp', {}).get('RcvbufErrors', 0)), int(found.get('Ip', {}).get('ReasmFails', 0))


# 켠 뒤로 쌓인 CPU 시간. 두 시점의 차이로 사용률을 구한다
def cpu_times():
    v = [int(x) for x in text_of('/proc/stat').split('\n', 1)[0].split()[1:9]]
    return sum(v), v[3] + v[4]                          # 전체, 쉬는 시간(idle + iowait)


def pressure(name):
    """작업이 막혀 기다린 시간의 누적 (마이크로초)"""
    # 첫 줄 끝의 total= 값. 커널이 이 기능을 끄면 0
    text = text_of(f'/proc/pressure/{name}')
    return int(text.split('\n', 1)[0].rpartition('=')[2]) if text else 0


# 디스크에서 메모리로 다시 읽어 온 횟수. 늘어나면 메모리가 모자란 것이다
def major_faults():
    for line in text_of('/proc/vmstat').splitlines():
        if line.startswith('pgmajfault '):
            return int(line.split()[1])
    return 0


def find(names):
    """이름 조각 → 프로세스 번호들"""
    out = {name: [] for name in names}
    for path in glob.glob('/proc/[0-9]*/cmdline') if names else []:
        pid = path.split('/')[2]
        command = text_of(path).replace('\0', ' ')
        for name in names:
            # 자기 자신의 명령줄에도 찾는 이름이 들어 있으므로 뺀다
            if name in command and 'sysprobe.py' not in command:
                out[name].append(pid)
    return out


def sched(pids):
    """스레드 → (실행을 기다린 ns, 실행 횟수)"""
    out = {}
    for pid in pids:
        # schedstat의 세 값: 실행한 ns, 실행을 기다린 ns, 실행 횟수
        for path in glob.glob(f'/proc/{pid}/task/*/schedstat'):
            v = text_of(path).split()
            if len(v) == 3:
                out[path] = (int(v[1]), int(v[2]))
    return out


def wait_ms(old, new):
    """실행 1회당 평균 대기 (ms). 새로 생긴 스레드는 다음 번부터 센다."""
    both = [k for k in new if k in old]
    runs = sum(new[k][1] - old[k][1] for k in both)
    return sum(new[k][0] - old[k][0] for k in both) / runs / 1e6 if runs else 0.0


# 지금의 누적값을 한꺼번에 읽는다. mono는 시계를 바꿔도 뒤로 가지 않는 시각이다
def snapshot(pids):
    return {'t': time.time(), 'mono': time.monotonic(), 'cpu': cpu_times(),
            'psi': [pressure(k) for k in ('cpu', 'memory', 'io')],
            'net': parse_snmp(text_of('/proc/net/snmp')), 'fault': major_faults(),
            'sched': {name: sched(p) for name, p in pids.items()}}


def sample(a, b):
    """두 시점 사이의 변화"""
    total, idle = b['cpu'][0] - a['cpu'][0], b['cpu'][1] - a['cpu'][1]
    dt = b['mono'] - a['mono']
    # 마이크로초 누적의 차이 → 시간 대비 %
    psi = [round((y - x) / 1e4 / dt, 2) for x, y in zip(a['psi'], b['psi'])]
    return {'t': b['t'], 'cpu': round(100 * (1 - idle / total), 1) if total else 0.0,
            'psi_cpu': psi[0], 'psi_mem': psi[1], 'psi_io': psi[2],
            'udp_drop': b['net'][0] - a['net'][0], 'ip_frag_fail': b['net'][1] - a['net'][1],
            'majfault': b['fault'] - a['fault'],
            'run_wait_ms': {name: round(wait_ms(a['sched'].get(name, {}), s), 3)
                            for name, s in b['sched'].items() if s}}


# 1초마다 한 줄씩 쓴다. 바로 flush하므로 중간에 죽어도 그때까지는 남는다
def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path, names = os.path.expanduser(sys.argv[1]), sys.argv[2:]
    if os.path.exists(path):
        sys.exit(f'이미 있는 파일: {path}')
    # x: 이미 있는 파일이면 실패한다. 옛 기록을 덮어쓰지 않는다
    with open(path, 'x') as f:
        pids = find(names)
        old, count = snapshot(pids), 0
        try:
            while True:
                time.sleep(PERIOD_S)
                count += 1
                # 노드가 다시 켜지면 번호가 바뀌므로 가끔 다시 찾는다
                if count % RESCAN == 0:
                    pids = find(names)
                new = snapshot(pids)
                f.write(json.dumps(sample(old, new), ensure_ascii=False) + '\n')
                f.flush()
                old = new
        except KeyboardInterrupt:
            print(f'{count}초 기록: {path}')


if __name__ == '__main__':
    main()
