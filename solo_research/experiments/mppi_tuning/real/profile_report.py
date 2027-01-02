"""CPU, GPU 사용량과 플레임그래프를 보고서 하나(HTML)로 만든다. 인터넷이 없어도 열린다.

  /usr/bin/python3 profile_report.py [기록] [--open]      <기록>.perf.jsonl, .perf.data(있으면) → <기록>.profile.html
기록을 안 적으면 ~/bags/mppi_real의 가장 최근 것. --open은 브라우저로 연다.
"""
import argparse
import collections
import glob
import html
import json
import os
import re
import subprocess

from perfmon import text_of

GROUPS = [('nav', '주행 (Nav2, MPPI, costmap)', r'mppi|nav2|costmap|controller|planner|collision|amcl|smoother|behavior|ant_|ompl|xtensor|layers|critic|\bpf_'),
          ('ros', '통신 (ROS, DDS, tf)', r'fastrtps|fastdds|fastcdr|rmw|rcl|\bros|libros|tf2|libstatistics|class_loader|eprosima|typesupport'),
          ('py', 'Python, numpy, OpenCV', r'python|numpy|opencv|_cv2|cv2|blas|\.py\b'),
          ('sys', '시스템, 그 밖', r'')]
SMALL = 0.0005          # 전체의 이만큼보다 작은 칸은 뺀다


def group_of(text):
    return next(key for key, _, pattern in GROUPS if re.search(pattern, text, re.I))


def short(symbol):
    """C++ 이름에서 템플릿과 인자를 줄인다"""
    out, depth = '', 0
    for c in symbol.replace('(anonymous namespace)::', '').replace('operator<', 'operator‹').replace('->', '→'):
        if c == '<':
            depth += 1
        elif c == '>':
            depth = max(0, depth - 1)
        elif not depth:
            out += c
    return out.split('(')[0].strip()[:140] or symbol[:140]


def stacks(lines):
    """perf script의 글 → (프로세스 번호, 명령, [(함수, 라이브러리)] 바깥쪽부터)"""
    head, frames = None, []
    for line in lines:
        if not line.strip():
            if head:
                yield (*head, frames[::-1])
            head, frames = None, []
        elif head is None:
            found = re.match(r'\s*(.+?)\s+(\d+)\s*(?:/\d+)?\s*:?\s*$', line)
            head = (found[2], found[1]) if found else None
        else:
            found = re.match(r'\s*[0-9a-f]+\s+(.*?)\s+\((.*?)\)\s*$', line)
            if found:
                library = os.path.basename(found[2])
                frames.append((f'[{library}]' if found[1] == '[unknown]' else short(re.sub(r'\+0x[0-9a-f]+$', '', found[1])), library))
    if head:
        yield (*head, frames[::-1])


def tree(samples, names):
    """{n 이름, v 표본 수, g 묶음, l 라이브러리, c 아래 칸들}"""
    root = dict(n='전체', v=0, g='sys', l='', c={})
    for pid, command, frames in samples:
        here, before = root, None
        root['v'] += 1
        for text, library in [(names.get(pid, command), ''), *frames]:
            if text == before and text.startswith('['):         # 이름 모르는 함수가 이어지면 한 칸으로
                continue
            here = here['c'].setdefault(text, dict(n=text, v=0, g=group_of(text + ' ' + library) if library else 'sys', l=library, c={}))
            here['v'] += 1
            before = text
    least = max(root['v'] * SMALL, 1)

    def pack(one):
        return {**one, 'c': [pack(x) for x in sorted(one['c'].values(), key=lambda x: -x['v']) if x['v'] >= least]}
    return pack(root)


def hottest(samples, count=15):
    """함수 자신이 쓴 시간(self)이 큰 순서"""
    own, total = collections.Counter(), 0
    for _, _, frames in samples:
        total += 1
        if frames:
            own[frames[-1]] += 1
    return [(text, library, 100 * n / total) for (text, library), n in own.most_common(count)]


def read_rows(path):
    rows = []
    with open(path, encoding='utf8') as page:
        for line in page:
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:        # 끄는 순간 잘린 줄
                pass
    if not rows:
        raise SystemExit('기록이 비었음: ' + path)
    return rows


def processes(rows):
    """프로세스별 평균과 최대. 없던 때는 0으로 친다"""
    names = {name for row in rows for name in row['proc']}
    out = []
    for name in names:
        v = [row['proc'].get(name, {}) for row in rows]
        get = lambda key: [x.get(key, 0.0) for x in v]
        out.append(dict(name=name, cpu=sum(get('cpu')) / len(v), cpu_max=max(get('cpu')), sys=sum(get('sys')) / len(v), mb=max(get('mb')), gpu=sum(get('gpu')) / len(v), gpu_mb=max(get('gpu_mb'))))
    return sorted(out, key=lambda x: (-x['cpu'], -x['gpu']))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('record', nargs='?')
    parser.add_argument('--open', action='store_true')
    args = parser.parse_args()
    record = args.record or max(glob.glob(os.path.expanduser('~/bags/mppi_real/*.perf.jsonl')), key=os.path.getmtime, default=None)
    if record is None:
        raise SystemExit('사용량 기록이 아직 없음. drive.py로 달리거나 perfmon.py로 잰다')
    path = os.path.abspath(os.path.expanduser(record)).removesuffix('.perf.jsonl')
    if not os.path.exists(path + '.perf.jsonl'):
        raise SystemExit('사용량 기록이 없음: ' + path + '.perf.jsonl')
    rows, flame, hot = read_rows(path + '.perf.jsonl'), None, []
    note = '이 기록에는 플레임그래프 자료가 없음. 달릴 때 --flame을 붙인다.'
    if os.path.exists(path + '.perf.data'):
        done = subprocess.run(['perf', 'script', '--no-inline', '-i', path + '.perf.data', '-F', 'comm,pid,ip,sym,dso'], capture_output=True, text=True, errors='replace')
        samples = list(stacks(done.stdout.splitlines()))
        names = json.loads(text_of(path + '.perf.names.json') or '{}')        # 번호 → 노드 이름
        if samples:
            flame, hot = tree(samples, names), hottest(samples)
        else:
            note = '플레임그래프 자료를 읽지 못함: ' + (done.stderr.strip()[-300:] or '표본 0개')
    data = dict(name=os.path.basename(path), rows=[{k: v for k, v in row.items() if k != 'proc'} for row in rows], proc=processes(rows), flame=flame, hot=hot, note=note, groups=[g[:2] for g in GROUPS])
    with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'profile_report.html'), encoding='utf8') as page:
        text = page.read()
    text = text.replace('__TITLE__', html.escape(data['name'])).replace('__DATA__', json.dumps(data, ensure_ascii=False).replace('<', '\\u003c'))
    with open(path + '.profile.html', 'w', encoding='utf8') as page:
        page.write(text)
    print(path + '.profile.html')
    if args.open:
        subprocess.Popen(['xdg-open', path + '.profile.html'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


if __name__ == '__main__':
    main()
