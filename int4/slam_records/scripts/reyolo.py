# reyolo.py <run> "<사람x,y;...>" <out.csv> [가중치] [imgsz] : 기록된 RGB 를 YOLO 에 다시 넣는다. 프레임마다 사람까지 거리 · 화면 각도, 그 방향에 걸친 박스의 신뢰도 (0.05 까지)
import sys,csv,math,os,time,numpy as np,cv2,rosbag2_py
from rclpy.serialization import deserialize_message as D
from sensor_msgs.msg import Image; from nav_msgs.msg import Odometry
from ultralytics import YOLO
run,ppl,out=sys.argv[1:4]; wt=sys.argv[4] if len(sys.argv)>4 else '/home/rokey/ares-int4/yolo11n.pt'; sz=int(sys.argv[5]) if len(sys.argv)>5 else 416
P=[tuple(map(float,p.split(',')[:2])) for p in ppl.split(';')]; r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=run+'/bag',storage_id='mcap'),rosbag2_py.ConverterOptions('','')); r.set_filter(rosbag2_py.StorageFilter(topics=['/robot1/camera/image_raw','/robot1/camera/depth/image_raw','/robot1/odom'])); O=[]; F=[]; Z=[]
while r.has_next():
    t,d,_=r.read_next()
    if t.endswith('odom'): m=D(d,Odometry); p=m.pose.pose; q=p.orientation; O.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))))
    else: m=D(d,Image); (Z if 'depth' in t else F).append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m))
O=np.array(O); zt=np.array([z[0] for z in Z]); M=YOLO(wt); cls=[k for k,v in M.names.items() if 'person' in v.lower()] or [0]; w=csv.writer(open(out,'w')); w.writerow('t person dist ang conf x0 y0 x1 y1 depth_at'.split()); shots=out[:-4]+'_shots'; os.makedirs(shots,exist_ok=True); T=[]
for t,m in F:
    k=min(len(O)-1,np.searchsorted(O[:,0],t-1e-4)); _,x,y,a=O[k]; near=[]
    for i,(px,py) in enumerate(P):
        d=math.hypot(px-x,py-y); b=(math.atan2(py-y,px-x)-a+math.pi)%(2*math.pi)-math.pi
        if d<6.5 and abs(b)<math.radians(46): near.append((i,d,b))
    if not near: continue
    im=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3); im=cv2.cvtColor(im,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else im.copy(); c=time.time(); B=M.predict(im,device='cpu',imgsz=sz,classes=cls,conf=.05,verbose=False)[0].boxes; T.append(time.time()-c); f=11/20.955*m.width; z=Z[np.abs(zt-t).argmin()][1]; dep=np.frombuffer(z.data,np.float32).reshape(z.height,-1)
    for i,d,b in near:
        u=m.width/2-math.tan(b)*(f/math.cos(math.radians(18)) if 0 else f); best=(0,0,0,0,0)
        for bb,cf in zip(B.xyxy.tolist(),B.conf.tolist()):
            if bb[0]-18<=u<=bb[2]+18 and cf>best[0]: best=(cf,*bb)
        col=dep[60:200,max(0,min(dep.shape[1]-1,int(u)))]; col=col[np.isfinite(col)]; w.writerow([round(t,2),i,round(d,2),round(math.degrees(b),1),*[round(v,3) for v in best],round(float(np.percentile(col,10)),2) if len(col) else -1])
        cv2.line(im,(int(u),0),(int(u),12),(0,255,255),2)
        if best[0]: cv2.rectangle(im,(int(best[1]),int(best[2])),(int(best[3]),int(best[4])),(0,0,255),1); cv2.putText(im,f"{best[0]:.2f}",(int(best[1]),max(12,int(best[2])-3)),0,.45,(0,0,255),1)
        cv2.imwrite(f"{shots}/p{i}_{t:07.2f}_{d:.1f}m.jpg",im)
print('프레임',len(T),'YOLO 시간 중앙 %.0f ms'%(1e3*np.median(T)))
