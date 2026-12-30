import os,sys,glob,numpy as np,yaml,cv2,rosbag2_py
from scipy.ndimage import distance_transform_edt as edt
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=os.path.expanduser('~/s2r_1227_1540'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
ty={t.name:t.type for t in r.get_all_topics_and_types()}; N='/robot4/'; D={}
r.set_filter(rosbag2_py.StorageFilter(topics=[N+x for x in ('battery_state','scan','amcl_pose','tf','tf_static')]))
while r.has_next():
    t,d,s=r.read_next(); D.setdefault(t[8:],[]).append((s*1e-9,deserialize_message(d,get_message(ty[t]))))
print('== 배터리')
for t,m in D['battery_state'][::7]: print(' %.0fs V%.2f I%.2f 잔량%.3f 충전량%.2f 용량%.2f 설계%.2f 온도%.0f'%(t-D['battery_state'][0][0],m.voltage,m.current,m.percentage,m.charge,m.capacity,m.design_capacity,m.temperature))
yaw=lambda q:np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
A=D['amcl_pose']; c=np.array([[m.pose.covariance[0],m.pose.covariance[7],m.pose.covariance[35]] for _,m in A])
sx=np.sqrt(np.maximum(c[:,0],c[:,1])); sy=np.degrees(np.sqrt(c[:,2]))
print('== amcl 표준편차 위치 m 중앙/95/99/최대',np.round(np.percentile(sx,[50,95,99,100]),3),'각도',np.round(np.percentile(sy,[50,95,99,100]),1),'갱신 간격 최대 %.1f'%np.diff([t for t,_ in A]).max())
TF={}
for k in ('tf','tf_static'):
    for t,m in D.get(k,[]):
        for x in m.transforms:
            TF.setdefault((x.header.frame_id.lstrip('/'),x.child_frame_id.lstrip('/')),[]).append((x.header.stamp.sec+x.header.stamp.nanosec*1e-9,x.transform.translation.x,x.transform.translation.y,yaw(x.transform.rotation)))
print('== tf',{k:len(v) for k,v in TF.items() if any(z in k[0]+k[1] for z in ('map','odom','rplidar','shell','base_link'))})
def lk(k,t):
    v=np.array(TF[k]); 
    if len(v)==1: return v[0,1:]
    i=np.searchsorted(v[:,0],t); i=min(max(i,0),len(v)-1); return v[i,1:]
def mul(a,b): return np.array([a[0]+np.cos(a[2])*b[0]-np.sin(a[2])*b[1],a[1]+np.sin(a[2])*b[0]+np.cos(a[2])*b[1],a[2]+b[2]])
st=[k for k in TF if k[1]=='rplidar_link']
las=None
if st:
    las=np.array(TF[st[0]][0][1:]); p=st[0][0]
    while p not in ('base_link','base_footprint'):
        q=[k for k in TF if k[1]==p]
        if not q: break
        las=mul(np.array(TF[q[0]][0][1:]),las); p=q[0][0]
print('라이다 위치',las)
if las is None: las=np.array([-.04,0,np.pi/2])
for y in sys.argv[1:]:
    try:
        Y=yaml.safe_load(open(y)); im=cv2.imread(os.path.join(os.path.dirname(y),Y['image']),0); occ=(255-im)/255.>Y.get('occupied_thresh',.65); dist=edt(~occ)*Y['resolution']; ox,oy=Y['origin'][:2]; H=im.shape[0]
    except Exception as e: print(y,e); continue
    def score(P,s):
        a=s.angle_min+np.arange(len(s.ranges))*s.angle_increment; R=np.array(s.ranges); k=np.isfinite(R)&(R>s.range_min)&(R<8); 
        if k.sum()<50: return np.nan
        L=mul(P,las); X=L[0]+R[k]*np.cos(a[k]+L[2]); Yy=L[1]+R[k]*np.sin(a[k]+L[2]); u=((X-ox)/Y['resolution']).astype(int); v=H-1-((Yy-oy)/Y['resolution']).astype(int)
        g=(u>=0)&(v>=0)&(u<im.shape[1])&(v<H); d=np.full(len(u),9.); d[g]=dist[v[g],u[g]]; return (d<.2).mean()
    res={}
    for dx,da in ((0,0),(.25,0),(.5,0),(1,0),(0,10),(0,20),(0,45)):
        S=[]
        for t,s in D['scan'][::5]:
            ts=s.header.stamp.sec+s.header.stamp.nanosec*1e-9
            try: P=mul(lk(('map','odom'),ts),lk(('odom','base_link') if ('odom','base_link') in TF else ('odom','base_footprint'),ts))
            except KeyError: continue
            for th in ((0,1.57,3.14,4.71) if dx else (0,)): S.append(score(P+np.array([dx*np.cos(th),dx*np.sin(th),np.radians(da)]),s))
        S=np.array(S); S=S[~np.isnan(S)]
        if len(S): res[(dx,da)]=np.round(np.percentile(S,[1,5,50,95]),2).tolist()
    print(y); [print('  위치오차 %.2f m 각도 %d도: 일치율 1/5/50/95%%'%k,v) for k,v in res.items()]
    print('== 연속 1초(7장) 미만이면 경보: 경보가 켜진 시간 비율')
    for dx,da in ((0,0),(.25,0),(.5,0),(1,0),(0,10),(0,20)):
        Q=[]
        for t,s in D['scan']:
            ts=s.header.stamp.sec+s.header.stamp.nanosec*1e-9; P=mul(lk(('map','odom'),ts),lk(('odom','base_link'),ts))
            Q.append([score(P+np.array([dx*np.cos(h),dx*np.sin(h),np.radians(da)]),s) for h in ((0,1.57,3.14,4.71) if dx else (0,))])
        Q=np.array(Q); print('  오차 %.2f m %d도'%(dx,da),{th:round(float(np.mean([np.all(Q[i:i+7]<th,axis=0) for i in range(len(Q)-6)])),3) for th in (.5,.6,.7,.8)})
    m=np.array(TF[('map','odom')]); print('  map-odom 한 번에 바뀐 양 최대 %.2f m'%np.hypot(np.diff(m[:,1]),np.diff(m[:,2])).max())
