import os,time,numpy as np
from ultralytics import YOLO
im=np.random.randint(0,255,(720,1280,3),np.uint8)
for w in ('yolo11n.pt','yolo11s.pt','yolo26s.pt','yolo11m.pt'):
    m=YOLO(os.path.expanduser('~/YOLO/')+w)
    for z in (640,1280):
        for _ in range(15): m.predict(im,imgsz=z,verbose=False,device=0,classes=[0])
        t=[]
        for _ in range(80):
            s=time.perf_counter(); m.predict(im,imgsz=z,verbose=False,device=0,classes=[0]); t.append(time.perf_counter()-s)
        print(w,z,'ms 중앙 %.1f 95%% %.1f'%(1e3*np.median(t),1e3*np.percentile(t,95)))
