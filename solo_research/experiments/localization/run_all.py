"""실험 A 전체를 돌린다. 사용: run_all.py <결과 CSV> <블록 수> [세션당 주행 수]
블록마다 방식 2 × 바퀴 2 = 4세션, 순서는 무작위. 세션마다 시뮬레이션을 새로 켠다. 이미 끝난 세션은 건너뛰므로 다시 실행하면 이어서 한다."""
import csv, os, signal, subprocess, sys, time
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.abspath(sys.argv[1]); BL = int(sys.argv[2]); N = int(sys.argv[3]) if len(sys.argv) > 3 else 6
LOG = os.path.splitext(OUT)[0] + '_log'; os.makedirs(LOG, exist_ok=True)
done = lambda k: sum((r['method'], r['wheel'], int(r['block'])) == k for r in csv.DictReader(open(OUT))) if os.path.exists(OUT) else 0
def session(k):
    name = '_'.join(map(str, k)); f = open(f'{LOG}/{name}_sim.log', 'w'); p = subprocess.Popen(['./sim.sh', *k[:2]], cwd=H, stdout=f, stderr=f, start_new_session=True)
    try:
        e = time.time() + 150
        while time.time() < e and p.poll() is None and 'SIM: 준비됨' not in open(f.name, errors='replace').read(): time.sleep(1)
        if 'SIM: 준비됨' not in open(f.name, errors='replace').read(): return '켜기 실패'
        with open(f'{LOG}/{name}_trial.log', 'w') as g:
            try: r = subprocess.run(['bash', '-c', f'source env.sh; exec /usr/bin/python3 -u session.py {k[0]} {k[1]} {k[2]} "{OUT}" {N}'], cwd=H, stdout=g, stderr=g, timeout=900).returncode
            except subprocess.TimeoutExpired: r = '시간초과'
        return '끝' if r == 0 else f'오류 {r}: ' + open(f'{LOG}/{name}_trial.log').read()[-300:]
    finally:
        if p.poll() is None: p.send_signal(signal.SIGTERM)
        try: p.wait(30)
        except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)
        time.sleep(2)
signal.signal(signal.SIGTERM, lambda *a: sys.exit(1))   # 꺼질 때 시뮬레이션도 함께 끈다
fail = []
for b in range(BL):
    ks = [(m, w, b) for m in ('amcl', 'slam') for w in ('ok', 'wheel')]
    for i in np.random.default_rng([7, b]).permutation(4):
        k = ks[i]
        if os.environ.get('ONLY') and os.environ['ONLY'] != ' '.join(k[:2]): continue        # 예: ONLY='amcl ok'
        for t in range(3):
            if done(k) >= N: break
            if done(k):                                   # 중간에 끊긴 세션은 그 줄을 옮겨 두고 처음부터 다시 한다
                rows = list(csv.DictReader(open(OUT))); keep = [r for r in rows if (r['method'], r['wheel'], int(r['block'])) != k]
                with open(os.path.splitext(OUT)[0] + '_중단.csv', 'a', newline='') as fh: csv.DictWriter(fh, rows[0]).writerows([r for r in rows if r not in keep])
                with open(OUT, 'w', newline='') as fh: w = csv.DictWriter(fh, rows[0]); w.writeheader(); w.writerows(keep)
            t0 = time.time(); r = session(k); print(time.strftime('%T'), k, f'시도 {t + 1}', r, f'{time.time() - t0:.0f}s', flush=True)
        if done(k) < N: fail.append(k)
print('전체 끝. 못 끝낸 세션:', fail or '없음')
