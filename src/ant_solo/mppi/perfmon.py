"""이 PC의 CPU와 GPU 사용량을 1초마다 프로세스별로 남긴다. 읽기만 한다. 로봇에는 아무것도 하지 않는다.

  /usr/bin/python3 perfmon.py <기록> --robot robot4                  끝내기: Ctrl+C.  <기록>.perf.jsonl
  /usr/bin/python3 perfmon.py <기록> --flame --seconds 20            플레임그래프 자료도 남긴다.  <기록>.perf.data
  /usr/bin/python3 profile_report.py <기록>                          위 둘을 보고서(<기록>.profile.html)로 만든다
drive.py가 달릴 때마다 켠다 (--flame은 drive.py에도 있다). CPU는 코어 하나가 100%이고, 커널 몫(sys)을 따로 적는다.
플레임그래프는 커널 설정이 필요하다. 재부팅하면 원래대로 돌아간다:  sudo sysctl kernel.perf_event_paranoid=2
"""
import argparse
import collections
import ctypes
import json
import os
import signal
import subprocess
import threading
import time

HZ = 99                 # 플레임그래프 표본 (초당). 100과 어긋나게 해 주기적인 일과 겹치지 않게 한다
RESCAN = 5              # 프로세스를 다시 찾는 간격 (초)
# 커널이 세는 단위: CPU 시간 한 칸, 메모리 한 쪽, 코어 수
TICK, PAGE, CORES = os.sysconf('SC_CLK_TCK'), os.sysconf('SC_PAGE_SIZE'), os.cpu_count()
# 결과에 적을 이름과 nvidia-smi에 물을 이름. 순서가 같아야 한다
GPU_KEYS = ['gpu', 'gpu_bus', 'gpu_mb', 'gpu_total_mb', 'gpu_w', 'gpu_c', 'gpu_mhz']
GPU_ASK = 'utilization.gpu,utilization.memory,memory.used,memory.total,power.draw,temperature.gpu,clocks.sm'
# 파이썬에 없는 prctl을 부르기 위한 C 라이브러리
LIBC = ctypes.CDLL(None)


# 파일을 읽는다. 그사이 끝난 프로세스면 빈 글자
def text_of(path):
    try:
        with open(path, errors='replace') as page:
            return page.read()
    except OSError:
        return ''


def flame_block():
    """플레임그래프를 못 하는 까닭. 할 수 있으면 None"""
    if int(text_of('/proc/sys/kernel/perf_event_paranoid') or 9) > 2:
        return '커널이 perf를 막고 있음. 먼저: sudo sysctl kernel.perf_event_paranoid=2'
    return None


# 숫자가 아니면 None
def number(text):
    try:
        return float(text)
    except ValueError:          # [N/A], -
        return None


def name_of(words):
    """ROS 노드 이름. 없으면 실행 파일이나 스크립트 이름"""
    for word in words:
        if word.startswith('__node:='):
            return word[8:]
    base = [os.path.basename(w) for w in words[:3]]
    if base[0].startswith('python') and len(base) > 1:
        return f'ros2 {words[2]}' if base[1] == 'ros2' and len(words) > 2 else base[1]
    return base[0]


def find(robot):
    """{번호: 이름}. 이 로봇의 ROS 노드와, 달리는 동안 함께 도는 도구"""
    found = {}
    # /proc 아래의 숫자 폴더가 프로세스 하나다. 명령줄에 이 로봇의 이름이 있거나 우리 도구면 고른다
    for pid in filter(str.isdigit, os.listdir('/proc')):
        words = [w for w in text_of(f'/proc/{pid}/cmdline').split('\0') if w]
        if words and os.path.basename(words[0]) != 'perf' and any(w == f'__ns:=/{robot}' or w.endswith(('/drive.py', '/stop_guard.py', '/sysprobe.py', '/perfmon.py')) or w == 'drive.py' or w == 'stop_guard.py' or w == f'namespace:={robot}' or w.startswith(f'/{robot}/') for w in words):
            found[pid] = name_of(words)
    return found


def used(pid):
    """(사용자 초, 커널 초, 메모리 MB, 시작 시각)"""
    # 프로세스 이름에 빈칸이나 괄호가 있을 수 있어 마지막 ') ' 뒤부터 나눈다. 11, 12, 19, 21번째가 차례로 사용자 시간, 커널 시간, 시작 시각, 메모리다
    tail = text_of(f'/proc/{pid}/stat').rpartition(') ')[2].split()
    return (int(tail[11]) / TICK, int(tail[12]) / TICK, int(tail[21]) * PAGE / 1e6, tail[19]) if len(tail) > 21 else None


# (전체, 쉰 시간)의 목록. 첫째는 모든 코어의 합, 그 뒤는 코어 하나씩
def cores():
    return [(sum(v[:8]), v[3] + v[4]) for v in ([int(x) for x in line.split()[1:]] for line in text_of('/proc/stat').splitlines() if line.startswith('cpu'))]


# 이 프로그램이 죽으면 자식(nvidia-smi, perf)도 커널이 끝내 준다. 1 = PR_SET_PDEATHSIG
def die_with_parent():
    LIBC.prctl(1, signal.SIGINT)


class Gpu:
    """nvidia-smi 둘을 켜 두고 줄이 올 때마다 마지막 값을 바꾼다. 없으면 빈 값"""

    def __init__(self):
        self.whole, self.parts, self.tools = {}, {}, []
        # 하나는 GPU 전체, 하나는 프로세스별 사용량
        for command, take in ((['nvidia-smi', f'--query-gpu={GPU_ASK}', '--format=csv,noheader,nounits', '-l', '1', '-i', '0'], self.take_whole), (['nvidia-smi', 'pmon', '-d', '1', '-s', 'um', '-i', '0'], self.take_part)):
            try:
                tool = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, preexec_fn=die_with_parent)
            except OSError:
                return
            self.tools.append(tool)
            threading.Thread(target=self.read, args=(tool, take), daemon=True).start()

    @staticmethod
    def read(tool, take):
        for line in tool.stdout:
            take(line)

    # GPU 전체: 쉼표로 나뉜 한 줄
    def take_whole(self, line):
        values = [number(v.strip()) for v in line.split(',')]
        if len(values) == len(GPU_KEYS):
            self.whole = dict(zip(GPU_KEYS, values))

    # 프로세스별 한 줄. 1=프로세스 번호, 3=GPU 사용률, 9=GPU 메모리(MB), 끝=이름
    def take_part(self, line):
        v = line.split()
        if len(v) > 9 and v[0].isdigit() and v[1].isdigit():
            self.parts[v[1]] = (time.monotonic(), number(v[3]) or 0.0, number(v[9]) or 0.0, v[-1] if len(v) == 12 else ' '.join(v[11:]))

    def now(self):
        # 3초 넘게 소식이 없는 프로세스는 끝난 것으로 본다
        fresh = {pid: v[1:] for pid, v in self.parts.items() if time.monotonic() - v[0] < 3}
        return dict(self.whole), fresh

    def stop(self):
        for tool in self.tools:
            tool.kill()         # pmon은 TERM에 안 꺼졌다
            tool.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('record')
    parser.add_argument('--robot', default='robot4')
    parser.add_argument('--seconds', type=float, default=1e9)
    parser.add_argument('--flame', action='store_true')
    args = parser.parse_args()
    # drive.py가 끝내라고 해도 Ctrl+C와 같은 길로 정리하게 한다
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    path, robot = os.path.abspath(os.path.expanduser(args.record)), args.robot.strip('/')
    why = flame_block() if args.flame else None
    if why:
        raise SystemExit(why)
    names = find(robot)
    # 자기 자신은 재지 않는다
    targets = [p for p in names if p != str(os.getpid())]
    if args.flame and not targets:
        raise SystemExit(f'/{robot}의 프로그램이 하나도 안 켜져 있음. 3번 칸의 주행 프로그램부터 켠다')
    perf, gpu, count = None, Gpu(), 0
    seen = dict(names)          # 플레임그래프에서 번호를 이름으로 바꿀 때 쓴다. 그때는 이미 꺼졌을 수 있다
    # x: 이미 있는 기록이면 실패한다. 덮어쓰지 않는다
    with open(path + '.perf.jsonl', 'x', encoding='utf8') as page:
        try:
            if args.flame:
                # 함수 호출 기록. 사용자 영역만, 초당 99번. 켤 때 있던 프로세스만 잰다
                perf = subprocess.Popen(['perf', 'record', '-q', '-e', 'cpu-clock:u', '-F', str(HZ), '--call-graph', 'fp', '--user-callchains', '-p', ','.join(targets), '-o', path + '.perf.data'],
                                        start_new_session=True, preexec_fn=die_with_parent)
            start = before = time.monotonic()
            old, whole = {pid: used(pid) for pid in names}, cores()
            while time.monotonic() - start < args.seconds:
                # 재는 데 걸린 시간을 빼고 쉬어 1초 간격을 맞춘다
                time.sleep(max(0.0, before + 1.0 - time.monotonic()))
                now, count = time.monotonic(), count + 1
                if count % RESCAN == 0:
                    names = find(robot)
                    seen.update(names)
                new, now_cores = {pid: used(pid) for pid in names}, cores()
                # 코어마다 쉬지 않은 시간의 비율. 첫째가 전체
                busy = [100 * (1 - (b[1] - a[1]) / (b[0] - a[0])) if b[0] > a[0] else 0.0 for a, b in zip(whole, now_cores)]
                graphics, parts = gpu.now()
                rows = collections.defaultdict(lambda: dict(cpu=0.0, sys=0.0, mb=0.0, gpu=0.0, gpu_mb=0.0))
                # 이름이 같은 프로세스는 한 줄로 더한다. 시작 시각이 다르면 번호만 같은 다른 프로세스라 뺀다
                for pid, name in names.items():
                    a, b = old.get(pid), new[pid]
                    if a and b and a[3] == b[3]:
                        row, dt = rows[name], now - before
                        row['cpu'] += 100 * (b[0] - a[0] + b[1] - a[1]) / dt
                        row['sys'] += 100 * (b[1] - a[1]) / dt
                        row['mb'] += b[2]
                # GPU를 쓰는 로봇 밖의 프로그램도 따로 적는다
                for pid, (load, memory, name) in parts.items():
                    row = rows[names.get(pid, f'{name} (로봇 밖)')]
                    row['gpu'], row['gpu_mb'] = row['gpu'] + load, row['gpu_mb'] + memory
                page.write(json.dumps({'t': time.time(), 'cores': CORES, 'cpu': round(busy[0], 1), 'core_max': round(max(busy[1:]), 1), **graphics,
                                       'proc': {k: {a: round(b, 1) for a, b in v.items()} for k, v in rows.items()}}, ensure_ascii=False) + '\n')
                page.flush()
                old, whole, before = new, now_cores, now
        except KeyboardInterrupt:
            pass
        finally:
            # 정리하는 동안 또 눌러도 끝까지 한다
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            gpu.stop()
            if perf and perf.poll() is None:
                # perf는 INT를 받아야 파일을 제대로 닫는다
                perf.send_signal(signal.SIGINT)
                try:
                    perf.wait(10)
                except subprocess.TimeoutExpired:
                    perf.kill()
            if perf:
                with open(path + '.perf.names.json', 'w', encoding='utf8') as names_page:
                    json.dump(seen, names_page, ensure_ascii=False)
    print(f'{count}초 기록: {path}.perf.jsonl')
    if perf and not (os.path.exists(path + '.perf.data') and os.path.getsize(path + '.perf.data')):
        raise SystemExit('★ 플레임그래프 자료가 남지 않음. 위의 perf 오류를 볼 것')


if __name__ == '__main__':
    main()
