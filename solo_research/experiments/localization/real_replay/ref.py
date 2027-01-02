"""기록을 읽어 npz로 저장하고, 스캔마다 지도에 맞춘 기준 궤적을 만든다"""
# 흐름: load(기록 읽기) → points(scan을 로봇 좌표로) → fit(지도에 맞추기) → 스캔마다 기준 위치 저장
import sys,os,pickle,numpy as np,rosbag2_py
from scipy.ndimage import distance_transform_edt as edt, map_coordinates as mc
from scipy.optimize import least_squares
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
# yaw: 쿼터니언 → 방향. mul: 자세 a 위에 b를 더함. inv: 자세를 거꾸로
yaw=lambda q:np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
def mul(a,b): return np.array([a[0]+np.cos(a[2])*b[0]-np.sin(a[2])*b[1],a[1]+np.sin(a[2])*b[0]+np.cos(a[2])*b[1],a[2]+b[2]])
def inv(a): c,s=np.cos(a[2]),np.sin(a[2]); return np.array([-c*a[0]-s*a[1],s*a[0]-c*a[1],-a[2]])
# raw: 재생에 쓸 메시지, M: map→odom, O: odom→base_link, ST: 고정 좌표, sc: scan, mp: 지도
def load(u):
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=u,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    ty={t.name:t.type for t in r.get_all_topics_and_types()}; raw=[];M=[];O=[];ST={};sc=[];mp=None
    while r.has_next():
        t,d,s=r.read_next(); k=t.split('/')[-1]
        if k not in('scan','tf','tf_static','map'): continue
        m=de(d,get_message(ty[t]))
        if k=='map': mp=m; continue
        if k=='scan': sc.append((s*1e-9,m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m)); raw.append((s,'scan',d)); continue
        keep=[]
        for x in m.transforms:
            f=(x.header.frame_id,x.child_frame_id); v=(s*1e-9,x.header.stamp.sec+x.header.stamp.nanosec*1e-9,x.transform.translation.x,x.transform.translation.y,yaw(x.transform.rotation))
            if k=='tf_static': ST[f]=x.transform
            # map→odom은 재생할 때 AMCL이 새로 만들 값이므로 raw에 넣지 않는다
            elif f==('map','odom'): M.append(v); continue
            elif f==('odom','base_link'): O.append(v)
            keep.append(x)
        if keep: raw.append((s,k,keep))
    return raw,np.array(M),np.array(O),ST,sc,mp
# 지도. dist는 그 자리에서 가장 가까운 벽까지의 거리
class Map:
    def __init__(s,m):
        i=m.info; a=np.array(m.data,dtype=np.int8).reshape(i.height,i.width); s.r=i.resolution; s.o=(i.origin.position.x,i.origin.position.y)
        s.d=edt(a<65)*s.r
    def dist(s,x,y): return mc(s.d,[(y-s.o[1])/s.r-.5,(x-s.o[0])/s.r-.5],order=1,mode='constant',cval=2.)
# t초 때의 바퀴 위치. 메시지 사이는 이어서 채운다
def odo(O,t): Y=np.unwrap(O[:,4]); return np.array([np.interp(t,O[:,1],O[:,2]),np.interp(t,O[:,1],O[:,3]),np.interp(t,O[:,1],Y)])
# scan 한 바퀴를 도는 동안 로봇도 움직인다. mode가 0이 아니면 그만큼 점을 되돌린다 (1과 -1은 도는 방향)
def points(m,las,O,t,mode):
    R=np.array(m.ranges); n=len(R); a=m.angle_min+np.arange(n)*m.angle_increment; k=np.isfinite(R)&(R>m.range_min)&(R<8)
    px=las[0]+R*np.cos(a+las[2]); py=las[1]+R*np.sin(a+las[2])
    if mode:
        T=m.scan_time or .135; f=(np.arange(n)/n if mode>0 else 1-np.arange(n)/n)*T
        Y=np.unwrap(O[:,4]); o0=odo(O,t); ox=np.interp(t+f,O[:,1],O[:,2])-o0[0]; oy=np.interp(t+f,O[:,1],O[:,3])-o0[1]; dy=np.interp(t+f,O[:,1],Y)-o0[2]
        c,s=np.cos(-o0[2]),np.sin(-o0[2]); tx,ty=c*ox-s*oy,s*ox+c*oy
        px,py=tx+np.cos(dy)*px-np.sin(dy)*py,ty+np.sin(dy)*px+np.cos(dy)*py
    return px[k],py[k]
# 점들이 벽에서 떨어진 거리. fit은 이것이 가장 작은 위치를 찾는다
def resid(P,p,mp): c,s=np.cos(P[2]),np.sin(P[2]); return mp.dist(P[0]+c*p[0]-s*p[1],P[1]+s*p[0]+c*p[1])
def fit(P,p,mp):
    # cauchy: 지도에 없는 사람이나 상자의 점에 끌려가지 않게 한다
    q=least_squares(lambda v:resid(v,p,mp),P,loss='cauchy',f_scale=.03,x_scale=[.05,.05,.03],diff_step=None,max_nfev=40); return q.x
if __name__=='__main__':
    u,out=sys.argv[1:3]; raw,M,O,ST,sc,mpm=load(u); mp=Map(mpm)
    sh=ST[('base_link','shell_link')]; lr=ST[('shell_link','rplidar_link')]
    las=mul((sh.translation.x,sh.translation.y,yaw(sh.rotation)),(lr.translation.x,lr.translation.y,yaw(lr.rotation))); print('라이다',las.round(3),'scan_time',sc[0][2].scan_time,'inc',sc[0][2].angle_increment,'len',len(sc))
    w=np.array([abs(odo(O,t+.13)[2]-odo(O,t)[2])/.13 for _,t,_ in sc]); v=np.array([np.hypot(*(odo(O,t+.13)-odo(O,t))[:2])/.13 for _,t,_ in sc])
    # 회전 중 왜곡 보정 방향을 자료로 고른다
    rot=np.where(w>.5)[0][::3]
    for mode in(0,1,-1):
        E=[]
        for i in rot:
            t=sc[i][1]; mo=M[np.searchsorted(M[:,0],sc[i][0])-1][2:]; p=points(sc[i][2],las,O,t,mode); P=fit(mul(mo,odo(O,t)),p,mp); E.append([np.median(resid(P,p,mp)),(resid(P,p,mp)<.05).mean()])
        print('회전 스캔',len(rot),'왜곡보정',mode,'잔차중앙 %.4f  5cm안 %.3f'%tuple(np.mean(E,0)))
    mode=int(sys.argv[3]) if len(sys.argv)>3 else -1   # -1: 두 기록 모두 잔차가 가장 작았다
    ref=[]
    off=None
    for i,(s,t,m) in enumerate(sc):
        # 출발값 두 가지: 앞에서 맞춘 결과를 이은 것, 로봇이 달리며 낸 위치. 더 잘 맞는 쪽을 쓴다
        o=odo(O,t); p=points(m,las,O,t,mode); rec=mul(M[min(max(np.searchsorted(M[:,0],s)-1,0),len(M)-1)][2:],o)
        best=None
        for g in ([mul(off,o)] if off is not None else [])+[rec]:
            P=fit(g,p,mp); r=resid(P,p,mp); c=np.minimum(r,.3).mean()
            if best is None or c<best[0]-1e-4: best=(c,P,(r<.1).mean(),(resid(P,p,mp)<.2).mean())
        P=best[1]; off=mul(P,inv(o)); ref.append((t,*P,best[2],best[3],v[i],w[i]))
    ref=np.array(ref); pickle.dump(dict(raw=raw,M=M,O=O,las=las,ref=ref,map=mpm,sc=[(a,b,np.array(c.ranges),c.angle_min,c.angle_increment,c.range_min) for a,b,c in sc]),open(out,'wb'))
    # 기준 자체가 깨끗한지 확인한다. 이웃한 스캔 사이의 움직임이 odom과 비슷해야 한다
    # 품질: 이웃 스캔 사이 기준 이동과 odom 이동의 차이
    D=[]
    for i in range(1,len(ref)):
        a=mul(inv(ref[i-1,1:4]),ref[i,1:4]); b=mul(inv(odo(O,ref[i-1,0])),odo(O,ref[i,0])); D.append((np.hypot(*(a-b)[:2]),abs((a[2]-b[2]+np.pi)%(2*np.pi)-np.pi)))
    D=np.array(D); print('기준 잡음(이웃 스캔, odom 대비) cm 50/95/max',(np.percentile(D[:,0],[50,95,100])*100).round(1),'도',np.degrees(np.percentile(D[:,1],[50,95,100])).round(2))
    print('기준 일치율(0.2m) 5/50%',np.percentile(ref[:,5],[5,50]).round(2),'(0.1m)',np.percentile(ref[:,4],[5,50]).round(2),'움직이는 비율',((v>.02)|(w>.05)).mean().round(2))
