import os,numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=os.path.expanduser('~/s2r_1227_1540'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
ty={t.name:t.type for t in r.get_all_topics_and_types()}; N='/robot4/'; D={}
r.set_filter(rosbag2_py.StorageFilter(topics=[N+x for x in ('battery_state','scan','odom','cmd_vel')]))
while r.has_next():
    t,d,s=r.read_next(); D.setdefault(t[8:],[]).append((s*1e-9,deserialize_message(d,get_message(ty[t]))))
st=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
b=D['battery_state']; s=np.array([st(m) for _,m in b]); print('배터리 측정시각 간격',np.round(np.unique(np.round(np.diff(s),1),return_counts=True),1).tolist())
sc=D['scan']; s=np.array([st(m) for _,m in sc]); a=np.array([t for t,_ in sc]); print('scan 점',len(sc[0][1].ranges),'각도 %.3f도'%np.degrees(sc[0][1].angle_increment),'측정간격 중앙 %.3f 최대 %.2f'%(np.median(np.diff(s)),np.diff(s).max()),'도착간격 95%% %.2f 최대 %.2f'%(np.percentile(np.diff(a),95),np.diff(a).max()),'범위',sc[0][1].range_min,sc[0][1].range_max,'직렬화 KB ~',(len(sc[0][1].ranges)+len(sc[0][1].intensities))*4/1e3)
print('도착간격 1초 초과',int((np.diff(a)>1).sum()))
o=D['odom']; to=np.array([st(m) for _,m in o]); w=np.array([m.twist.twist.angular.z for _,m in o]); v=np.array([m.twist.twist.linear.x for _,m in o])
acc=(w[2:]-w[:-2])/(to[2:]-to[:-2]); print('odom 회전속도 최대 %.2f, 각가속도 99%% %.2f 최대 %.2f'%(abs(w).max(),np.percentile(abs(acc),99),abs(acc).max()))
c=D['cmd_vel']; tc=np.array([t for t,_ in c]); cw=np.array([m.twist.angular.z for _,m in c])
j=np.where((abs(np.diff(cw))>.4))[0]; print('회전 명령 급변',len(j))
ta=np.array([t for t,_ in o])
for k in j[:6]:
    q=(ta>tc[k+1]-.05)&(ta<tc[k+1]+.7); print(' 명령 %.2f->%.2f'%(cw[k],cw[k+1]),'odom',[(round(x-tc[k+1],2),round(y,2)) for x,y in zip(ta[q],w[q])][:14])
still=(abs(w)<.01)&(abs(v)<.005)
cur=[(m.current,abs(np.interp(t,ta,abs(w)+abs(v)))) for t,m in b]; print('전류(정지)',np.round([x for x,y in cur if y<.01],2)); print('전류(이동)',np.round([x for x,y in cur if y>=.01],2))
g=np.where(np.diff(tc)>.5)[0]; print('cmd_vel 끊김 >0.5s',len(g))
last=tc[-1]; q=(ta>last-.2)&(ta<last+1.2); print('마지막 명령 뒤 odom v',cw[-1],[(round(x-last,2),round(a_,2),round(b_,2)) for x,a_,b_ in zip(ta[q],v[q],w[q])][:20])
