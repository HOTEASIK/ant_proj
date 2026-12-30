"""주행 실험을 돌린다. 끊겨도 같은 명령으로 이어서 한다. 화면은 띄우지 않는다.
  run_all.py tune              MPPI 조정 4개 × 빈 길 4회
  run_all.py screen <MPPI 이름>  예선: DWB, MPPI, RPP, Graceful, ShimDWB × 4상황 × 4회
  run_all.py main <방식,방식,방식>  본선: 3개 × 4상황 × 30회 (탈락한 방식은 일찍 멈춤)
  run_all.py gap <방식,방식,방식>   가림 단계: 3개 × 틈 6단계 × 10회"""
import os, shutil, signal, subprocess, sys, time
import analyze, gap_stage
from make_params import MPPI_TUNE
H = os.path.dirname(os.path.abspath(__file__)); STAGE = sys.argv[1]; RES = H + '/result'; OUT = f'{RES}/{STAGE}.csv'
if STAGE == 'tune': CTRL = list(MPPI_TUNE)
elif len(sys.argv) < 3: sys.exit(__doc__)
elif STAGE == 'screen': CTRL = ['DWB', *([sys.argv[2]] if sys.argv[2] != '없음' else []), 'RPP', 'Graceful', 'ShimDWB']
else: CTRL = sys.argv[2].split(',')
BASE = dict(tune=1000, screen=100, main=0, gap=2000)[STAGE]         # 단계마다 다른 블록 번호 = 처음 보는 조건
SC = ('T1',) if STAGE == 'tune' else gap_stage.SCENES if STAGE == 'gap' else analyze.SC; COUNT = gap_stage.BLOCKS if STAGE == 'gap' else analyze.BLOCKS[STAGE]; SESSION = 'gap_session.py' if STAGE == 'gap' else 'session.py'; LOG = f'{RES}/{STAGE}_log'; os.makedirs(LOG, exist_ok=True)
subprocess.run(['/usr/bin/python3', H + '/make_params.py'], check=True); shutil.copytree(H + '/params', f'{RES}/{STAGE}_params', dirs_exist_ok=True)


def left(b):
    R = analyze.load(OUT); have = {(r['controller'], r['scene'], r['block']) for r in R}
    return [(c, s) for c in CTRL for s in SC if (c, s, str(b)) not in have and not (STAGE == 'main' and analyze.stopped(R, c))]


def session(b, name):
    f = open(f'{LOG}/{name}_sim.log', 'w'); p = subprocess.Popen(['./sim.sh'], cwd=H, stdout=f, stderr=f, start_new_session=True)
    try:
        e = time.time() + 150
        while time.time() < e and p.poll() is None and 'SIM: 준비됨' not in open(f.name, errors='replace').read(): time.sleep(1)
        if 'SIM: 준비됨' not in open(f.name, errors='replace').read(): return '켜기 실패'
        with open(f'{LOG}/{name}_trial.log', 'w') as g:
            try: r = subprocess.run(['bash', '-c', f'source env.sh; exec /usr/bin/python3 -u {SESSION} {STAGE} {b} "{OUT}" {",".join(CTRL)}'], cwd=H, stdout=g, stderr=g, timeout=2700).returncode
            except subprocess.TimeoutExpired: r = '시간초과'
        return '끝' if r == 0 else f'오류 {r}: ' + open(f'{LOG}/{name}_trial.log').read()[-400:]
    finally:
        if p.poll() is None: p.send_signal(signal.SIGTERM)
        try: p.wait(30)
        except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)
        time.sleep(2)


signal.signal(signal.SIGTERM, lambda *a: sys.exit(1)); bad = []
for b in range(BASE, BASE + COUNT):
    for k in range(3):
        if not left(b): break
        t = time.time(); r = session(b, f'{b}_{k}'); print(time.strftime('%T'), f'블록 {b} 시도 {k + 1}: {r}, 남은 것 {len(left(b))}, {time.time() - t:.0f}초', flush=True)
    if left(b): bad.append(b)
print('못 끝낸 블록:', bad or '없음'); gap_stage.report(analyze.load(OUT), f'{RES}/gap_raw') if STAGE == 'gap' else analyze.report(analyze.load(OUT), STAGE)
