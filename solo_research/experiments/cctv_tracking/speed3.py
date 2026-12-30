import time,sys,numpy as np,cv2,torch,os
from ultralytics import YOLO
from ultralytics.utils import ASSETS
R=os.path.expanduser('~/YOLO/'); im=cv2.imread(str(ASSETS/'bus.jpg')); f=np.full((720,1280,3),114,np.uint8); s=cv2.resize(im,None,fx=720/im.shape[0],fy=720/im.shape[0]); f[:,300:300+s.shape[1]]=s
def t(fn,n=40):
    for _ in range(8): fn()
    o=[]
    for _ in range(n): a=time.perf_counter(); fn(); o.append((time.perf_counter()-a)*1e3)
    return f'{np.median(o):6.1f} {np.percentile(o,95):6.1f}'
print('검출만, 웹캠 3장 한꺼번에 (중앙값, 95% ms)')
for m in ('yolo11n','yolo11s','yolo26s','yolo12s','yolo11m','yolo11l'):
    y=YOLO(R+m+'.pt'); print(m,*(f'{z}: '+t(lambda: y.predict([f]*3,imgsz=z,classes=[0],half=True,device=0,verbose=False)) for z in (640,960,1280)),flush=True)
print('사람 수',len(YOLO(R+'yolo26s.pt').predict(f,imgsz=1280,classes=[0],verbose=False)[0]))
print('검출+추적 1대, yolo26s 1280')
y=YOLO(R+'yolo26s.pt'); print('predict',t(lambda: y.predict(f,imgsz=1280,classes=[0],half=True,device=0,verbose=False)))
for k in ('bytetrack','botsort','ocsort','fasttrack','tracktrack','ultralytics-tracker'):
    y=YOLO(R+'yolo26s.pt'); print(k,t(lambda: y.track(f,imgsz=1280,classes=[0],half=True,device=0,verbose=False,persist=True,tracker=k+'.yaml')),flush=True)
