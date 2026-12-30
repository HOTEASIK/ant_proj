import os,time,glob,numpy as np,torch
from ultralytics import YOLO
R=os.path.expanduser('~/YOLO/'); im=np.random.randint(0,255,(640,640,3),np.uint8)
for w in ('yolo11n.pt','yolo11s.pt','yolo26s.pt','yolo11m.pt'):
    m=YOLO(R+w); person=[k for k,v in m.names.items() if v=='person']
    for z in (640,320):
        for _ in range(15): m.predict(im,imgsz=z,verbose=False,device=0)
        t=[]
        for _ in range(100):
            s=time.perf_counter(); m.predict(im,imgsz=z,verbose=False,device=0,classes=person or None); t.append(time.perf_counter()-s)
        print(w,z,'person',bool(person),'ms 중앙 %.1f 95%% %.1f'%(1e3*np.median(t),1e3*np.percentile(t,95)),'GPU MB',torch.cuda.max_memory_allocated()//2**20)
p=glob.glob(os.path.expanduser('~/rokey_mini_proj/**/amr_yolo26s_best.pt'),recursive=True)
print(p and YOLO(p[0]).names)
