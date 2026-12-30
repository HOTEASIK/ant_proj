import cv2,numpy as np,time
a=cv2.aruco; rng=np.random.default_rng(0); print('cv2',cv2.__version__)
f=881.8; S=.10
def run(name,res,dist,ang,dark,n=150):
    d=a.getPredefinedDictionary(getattr(a,name)); fr=f*res/640
    prm=a.DetectorParameters_create() if hasattr(a,'DetectorParameters_create') else a.DetectorParameters()
    det=(lambda g:a.detectMarkers(g,d,parameters=prm)) if hasattr(a,'detectMarkers') else a.ArucoDetector(d,prm).detectMarkers
    ok=wrong=0;t=0
    for i in range(n):
        id=int(rng.integers(50)); m=a.drawMarker(d,id,240) if hasattr(a,'drawMarker') else a.generateImageMarker(d,id,240)
        m=cv2.copyMakeBorder(m,40,40,40,40,cv2.BORDER_CONSTANT,value=255); h=S/2*320/240
        th=np.radians(ang); ro=np.radians(rng.uniform(-15,15)); c=np.array([[-h,-h,0],[h,-h,0],[h,h,0],[-h,h,0]])
        Rz=np.array([[np.cos(ro),-np.sin(ro),0],[np.sin(ro),np.cos(ro),0],[0,0,1]]);Ry=np.array([[np.cos(th),0,np.sin(th)],[0,1,0],[-np.sin(th),0,np.cos(th)]])
        P=c@Rz.T@Ry.T+[rng.uniform(-.1,.1)*dist,rng.uniform(-.1,.1)*dist,dist]; p=(P[:,:2]/P[:,2:]*fr+res/2).astype(np.float32)
        ss=4; H=cv2.getPerspectiveTransform(np.float32([[0,0],[320,0],[320,320],[0,320]]),p*ss)
        img=cv2.warpPerspective(m,H,(res*ss,res*ss),flags=cv2.INTER_AREA,borderValue=110); img=cv2.resize(img,(res,res),interpolation=cv2.INTER_AREA)
        img=cv2.GaussianBlur(img,(0,0),.8).astype(float)*dark+rng.normal(0,6,(res,res)); img=np.clip(img,0,255).astype(np.uint8)
        img=cv2.imdecode(cv2.imencode('.jpg',img,[1,80])[1],0); s=time.perf_counter(); _,ids,_=det(img); t+=time.perf_counter()-s
        L=[] if ids is None else list(ids.flatten()); ok+=id in L; wrong+=any(x!=id for x in L)
    return f'{100*ok/n:.0f}%/{wrong}', 1000*t/n
for name in ('DICT_4X4_50','DICT_5X5_50'):
  for res in (640,320):
    for ang,dark in ((0,1),(45,1),(60,1),(0,.2)):
      r=[run(name,res,D,ang,dark) for D in (1,2,3,4,5)]
      print(name,res,'각도',ang,'밝기',dark,'| 1~5m 검출/오인:',' '.join(x[0] for x in r),'| ms %.1f'%np.mean([x[1] for x in r]))
