"""result/raw/*.npz → result/result.csv와 요약 표.  움직이는 스캔만 센다"""
import glob,os,pickle,csv,sys,numpy as np
H=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H)
from ref import mul,odo,Map,resid,points
C=os.path.expanduser('~/.cache/amcl_replay/'); R=[]
class S: pass
for b in 'AB':
    B=pickle.load(open(C+b+'.pkl','rb')); O,ref,sc,las=B['O'],B['ref'],B['sc'],B['las']; mp=Map(B['map']); od=np.array([odo(O,t) for t in ref[:,0]]); t0=B['raw'][0][0]*1e-9
    pts=[]
    for s,t,r,a0,da,rm in sc:      # 일치율은 match_node처럼 왜곡 보정 없이 잰다
        m=S(); m.ranges,m.angle_min,m.angle_increment,m.range_min,m.scan_time=r,a0,da,rm,0; pts.append(points(m,las,O,t,0))
    mv=(ref[:,6]>.02)|(ref[:,7]>.05)
    for f in sorted(glob.glob(f'{H}/result/raw/{b}_*.npz'))+[f'실물/{b}_0.25_0.2_real_0.npz']:   # real: 로봇이 달리면서 실제로 낸 보정
        _,d,a,i,k=os.path.basename(f)[:-4].split('_'); z=dict(mo=B['M'][:,[0,2,3,4]],cpu=np.nan,late=0) if f.startswith('실물') else np.load(f); mo=z['mo']; E=[]
        for j in range(len(ref)):
            n=np.searchsorted(mo[:,0],sc[j][0],side='left')-1      # 그 스캔이 오기 전까지 나온 가장 새 보정 (제어기가 실제로 쓰는 값)
            if ref[j,0]-t0<3 or n<0: continue
            P=mul(mo[n,1:],od[j]); e=np.hypot(*(P[:2]-ref[j,1:3])); y=abs((P[2]-ref[j,3]+np.pi)%(2*np.pi)-np.pi); E.append((ref[j,0]-t0,e,np.degrees(y),(resid(P,pts[j],mp)<.2).mean(),mv[j]))
        E=np.array(E); G=E[E[:,4]>0]; ch=np.abs(np.diff(mo[:,1:],axis=0)).max(1)>1e-9; ct=mo[1:][ch][:,0]
        ok=E[:,1]<.10; rec=next((E[q,0]-1 for q in range(len(E)) if ok[q:q+15].all()),np.inf)     # 오차 0.10 m 이하가 2초 이어진 첫 시각
        R.append(dict(bag=b,d=float(d),a=float(a),init=i,rep=int(k),err50=np.median(G[:,1])*100,err95=np.percentile(G[:,1],95)*100,errmax=G[:,1].max()*100,yaw50=np.median(G[:,2]),yaw95=np.percentile(G[:,2],95),match50=np.median(G[:,3]),match5=np.percentile(G[:,3],5),low=(G[:,3]<.7).mean()*100,n=len(ct),gap=np.median(np.diff(ct)),recover=rec,cpu=float(z['cpu']),late=float(z['late'])))
w=csv.DictWriter(open(H+'/result/result.csv','w'),R[0].keys()); w.writeheader(); [w.writerow({k:round(v,4) if isinstance(v,float) else v for k,v in r.items()}) for r in R]
K=['err50','err95','errmax','yaw50','yaw95','match50','match5','low','n','gap','recover','cpu']
for i in('real','jit','ok','off'):
    for b in 'AB':
        print(f'\n{b} 초기위치 {i}\n  d    a   n회 '+' '.join(f'{k:>8}' for k in K)+'  err95 범위')
        for d,a in sorted({(r['d'],r['a']) for r in R},reverse=True):
            g=[r for r in R if (r['bag'],r['init'],r['d'],r['a'])==(b,i,d,a)]
            if g: print(f'{d:.2f} {a:.2f} {len(g):3d}  '+' '.join(f"{np.mean([r[k] for r in g]):8.2f}" for k in K),'  %.1f~%.1f'%(min(r['err95'] for r in g),max(r['err95'] for r in g)))
print('\n재생 밀림 최대(s)',max(r['late'] for r in R),'실행',len(R))
