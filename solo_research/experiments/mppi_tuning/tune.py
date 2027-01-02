"""MPPI 조정. 시뮬레이션에서 달리고, 주행마다 rosbag을 남기고, 표로 견준다.

  tune.py run <묶음,묶음> <상황,상황> <첫 블록> <블록 수> [결과 이름] [--video]
      --video: rosbag과 함께 영상도 남긴다. 견줄 주행은 모두 켜거나 모두 끈다 (PC 부하가 달라진다)
      예: tune.py run base,f_ac T2,G4 4000 2
  tune.py report [결과 이름]

상황: T1 빈 길, T2 상자, T3 좁은 문, T4 사람, G1~G5 막대로 막기 (G4 = 틈 60 cm)
같은 블록에서는 모든 묶음이 같은 조건을 받는다. 끊겨도 같은 명령으로 이어서 한다.
도메인 79, 이 PC 안에서만 돈다. 실제 로봇은 움직이지 않는다.
"""
import os
import signal
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
STUDY = os.path.join(HERE, '..', 'nav2_plugins')
sys.path[:0] = [HERE, STUDY]
import analyze          # noqa: E402
import tune_session     # noqa: E402

# 흐름: run → (블록마다) missing으로 남은 것 확인 → session으로 시뮬레이션을 켜고 달리고 끔 → report로 표 출력
SCRIPT = 'tune_session.py'      # 한 블록을 달리는 파일. tripod.py가 바꿔 쓴다


# 결과 CSV의 위치
def out_file(name):
    return os.path.join(HERE, 'result', f'{name}.csv')


# 아직 안 달린 (묶음, 상황). 끊긴 뒤 같은 명령으로 이어서 할 수 있는 까닭이다
def missing(out, sets, scenes, block):
    done = {(r['controller'], r['scene'], r['block']) for r in analyze.load(out)}
    return [(c, s) for c in sets for s in scenes if (c, s, str(block)) not in done]


def session(out, sets, scenes, block, log):
    """시뮬레이션을 켜고 블록 하나를 달린 뒤 끈다."""
    with open(log + '_sim.log', 'w') as sim_log:
        # start_new_session: 시뮬레이션과 그 자식들을 한 묶음으로 만들어, 끝낼 때 한꺼번에 끈다
        sim = subprocess.Popen(['./sim.sh'], cwd=STUDY, stdout=sim_log, stderr=sim_log, start_new_session=True)
        try:
            # 최대 150초 동안 "준비됨"이 나오기를 기다린다
            end = time.time() + 150
            ready = False
            while time.time() < end and sim.poll() is None and not ready:
                time.sleep(1)
                ready = 'SIM: 준비됨' in open(log + '_sim.log', errors='replace').read()
            if not ready:
                return '켜기 실패'
            # 주행은 다른 프로세스로 돌린다. 주행이 죽어도 이 프로그램은 다음 시도를 할 수 있다
            command = f'source env.sh; exec /usr/bin/python3 -u "{HERE}/{SCRIPT}" mppi {block} "{out}" {",".join(sets)} {",".join(scenes)}'
            with open(log + '_trial.log', 'w') as trial_log:
                try:
                    code = subprocess.run(['bash', '-c', command], cwd=STUDY, stdout=trial_log, stderr=trial_log, timeout=3000).returncode
                except subprocess.TimeoutExpired:
                    code = '시간 초과'
            return '끝' if code == 0 else f'오류 {code}: ' + open(log + '_trial.log').read()[-300:]
        finally:
            # 어떻게 끝나든 시뮬레이션을 끈다. 남아 있으면 다음 블록과 섞인다
            if sim.poll() is None:
                sim.send_signal(signal.SIGTERM)
            try:
                sim.wait(30)
            except subprocess.TimeoutExpired:
                os.killpg(sim.pid, signal.SIGKILL)
            time.sleep(2)


def run(sets, scenes, first, count, name):
    # 달리기 전에 묶음 이름과 값을 모두 확인한다. 몇 시간 뒤에 오타로 멈추지 않게 하기 위해서다
    known, base = tune_session.load_sets(), tune_session.base_values()
    for one in sets:
        if one not in known:
            sys.exit(f'sets.yaml에 없는 묶음: {one}')
        tune_session.full_set(one, known, base)
    out = out_file(name)
    logs = os.path.join(HERE, 'result', 'log')
    os.makedirs(logs, exist_ok=True)
    # 블록 하나 = 같은 조건에서 모든 묶음을 한 번씩. 실패하면 3번까지 다시 한다
    for block in range(first, first + count):
        for attempt in range(3):
            if not missing(out, sets, scenes, block):
                break
            start = time.time()
            text = session(out, sets, scenes, block, f'{logs}/{name}_{block}_{attempt}')
            print(time.strftime('%T'), f'블록 {block} 시도 {attempt + 1}: {text}, 남은 것 {len(missing(out, sets, scenes, block))}, {time.time() - start:.0f}초', flush=True)
    report(name)


def report(name):
    rows = analyze.load(out_file(name))
    scenes = sorted({r['scene'] for r in rows})
    print(f'\n# {name}: {len(rows)}회. 거리, 시간, 가감속, 흔들림은 중앙값\n')
    print('| 묶음 | 도착 | 충돌 | ' + ' | '.join(scenes) + ' | 최소 거리 m | 가장 나쁜 거리 m | 시간 s | 가감속 | 회전 흔들림 | 복구 |\n|' + '---|' * (9 + len(scenes)))
    # base를 맨 위에 두어 견주기 쉽게 한다
    for one in sorted({r['controller'] for r in rows}, key=lambda c: (c != 'base', c)):
        own = analyze.of(rows, one)
        cells = [f'{len(x) - analyze.fails(x)}/{len(x)}' for x in (analyze.of(rows, one, s) for s in scenes)]
        near = analyze.num(own, 'min_gap')
        print(f'| {one} | {len(own) - analyze.fails(own)}/{len(own)} | {analyze.hits(own)} | ' + ' | '.join(cells)
              + f" | {np.median(near):.2f} | {near.min():.2f} | {analyze.med(own, 'time_s'):.1f} | {analyze.med(own, 'acc95'):.2f} | {analyze.med(own, 'wz_rough'):.1f} | {analyze.num(own, 'recov').sum():.0f} |")


if __name__ == '__main__':
    # 밖에서 끄면 finally를 지나 시뮬레이션까지 정리되게 한다
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    if '--video' in sys.argv:
        sys.argv.remove('--video')
        SCRIPT = 'video_session.py'
    if len(sys.argv) >= 6 and sys.argv[1] == 'run':
        run(sys.argv[2].split(','), sys.argv[3].split(','), int(sys.argv[4]), int(sys.argv[5]), sys.argv[6] if len(sys.argv) > 6 else 'try')
    elif len(sys.argv) >= 2 and sys.argv[1] == 'report':
        report(sys.argv[2] if len(sys.argv) > 2 else 'try')
    else:
        sys.exit(__doc__)
