"""모든 조합을 무작위 순서로 동시에 72개씩 돌린다. 끝난 것은 건너뛴다.  source env.sh; python3 run_all.py"""
import os,random,subprocess,queue
from concurrent.futures import ThreadPoolExecutor
H=os.path.dirname(os.path.abspath(__file__)); C=os.path.expanduser('~/.cache/amcl_replay')
SET=[(.25,.2),(.25,.1),(.15,.1),(.10,.2),(.10,.1),(.05,.05)]     # (update_min_d, update_min_a). 첫째가 현재 값
J=[(b,d,a,i,k) for b in 'AB' for d,a in SET for i,n in(('ok',5),('off',3),('jit',6)) for k in range(n)]; random.Random(7).shuffle(J)
dom=queue.Queue(); [dom.put(x) for x in range(1,73)]
def go(j):
    b,d,a,i,k=j; o=f'{H}/result/raw/{b}_{d}_{a}_{i}_{k}.npz'
    if os.path.exists(o): return
    x=dom.get()
    try:
        for _ in range(3):
            r=subprocess.run(['/usr/bin/python3',H+'/replay.py',f'{C}/{b}.pkl',str(d),str(a),str(k),i,o],env={**os.environ,'ROS_DOMAIN_ID':str(x)},capture_output=True,text=True)
            if os.path.exists(o): print(r.stdout.strip().split('/')[-1],flush=True); return
            print('다시',j,r.stderr[-300:],flush=True)
    finally: dom.put(x)
if __name__=='__main__':
    os.makedirs(H+'/result/raw',exist_ok=True)
    with ThreadPoolExecutor(72) as p: list(p.map(go,J))
    print('끝')
