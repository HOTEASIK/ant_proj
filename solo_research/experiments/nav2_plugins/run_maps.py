"""맵 단계를 돌린다: 맵 5개 × 방식 × 상황 2개 × 4회. 모든 주행을 녹화한다. 끊겨도 같은 명령으로 이어서 한다.
  run_maps.py <방식,방식,...> [블록 수] [맵,맵,...]
블록마다 모든 맵을 한 바퀴 돈다. 그래서 첫 바퀴만 끝나도 맵·방식마다 영상이 하나 이상 생긴다."""
import os, shutil, signal, subprocess, sys, time
import analyze, map_stage as ms
H = os.path.dirname(os.path.abspath(__file__)); RES = H + '/result'; OUT = os.environ.get('OUT') or RES + '/maps.csv'; LOG = os.path.splitext(OUT)[0] + '_log'; BASE = 3000
if len(sys.argv) < 2: sys.exit(__doc__)
CTRL = sys.argv[1].split(','); COUNT = int(sys.argv[2]) if len(sys.argv) > 2 else ms.BLOCKS; MAPS = sys.argv[3].split(',') if len(sys.argv) > 3 else list(ms.MAPS)
os.makedirs(LOG, exist_ok=True); subprocess.run(['/usr/bin/python3', H + '/make_params.py'], check=True)
for m in MAPS: ms.scene_file(m, H + '/params')
shutil.copytree(H + '/params', os.path.splitext(OUT)[0] + '_params', dirs_exist_ok=True)


def left(m, b):
    have = {(r['controller'], r['scene'], r['block']) for r in analyze.load(OUT)}; return [(c, s) for c in CTRL for s in ms.scenes(m) if (c, s, str(b)) not in have]


def session(m, b, name):
    env = dict(os.environ, SCENE=f'scene_{m}.yaml', MAPFILE=ms.MAPS[m]['yaml'], MAP=m); f = open(f'{LOG}/{name}_sim.log', 'w'); p = subprocess.Popen(['./sim.sh'], cwd=H, env=env, stdout=f, stderr=f, start_new_session=True)
    try:
        e = time.time() + 210
        while time.time() < e and p.poll() is None and 'SIM: 준비됨' not in open(f.name, errors='replace').read(): time.sleep(1)
        if 'SIM: 준비됨' not in open(f.name, errors='replace').read(): return '켜기 실패'
        with open(f'{LOG}/{name}_trial.log', 'w') as g:
            try: r = subprocess.run(['bash', '-c', f'source env.sh; exec /usr/bin/python3 -u map_session.py maps {b} "{OUT}" {",".join(CTRL)}'], cwd=H, env=env, stdout=g, stderr=g, timeout=2700).returncode
            except subprocess.TimeoutExpired: r = '시간초과'
        return '끝' if r == 0 else f'오류 {r}: ' + open(f'{LOG}/{name}_trial.log').read()[-400:]
    finally:
        if p.poll() is None: p.send_signal(signal.SIGTERM)
        try: p.wait(30)
        except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)
        time.sleep(2)


signal.signal(signal.SIGTERM, lambda *a: sys.exit(1)); bad = []
for b in range(BASE, BASE + COUNT):
    for m in MAPS:
        for k in range(3):
            if not left(m, b): break
            t = time.time(); r = session(m, b, f'{m}_{b}_{k}'); print(time.strftime('%T'), f'{m} 블록 {b} 시도 {k + 1}: {r}, 남은 것 {len(left(m, b))}, {time.time() - t:.0f}초', flush=True)
        if left(m, b): bad.append((m, b))
print('못 끝낸 것:', bad or '없음')
