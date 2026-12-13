# pair.py <run_bag> "<사람 x,y,방향,자세;...>" <out.csv> : 같은 프레임을 기본/미세조정 × 416/640 에 넣고, 사람 몸을 화면에 투영해 '맞는 박스' 인지 본다. 깊이로 가려졌는지도 본다
import sys,math,csv,time,numpy as np,cv2,rosbag2_py,os
from rclpy.serialization import deserialize_message as D
from sensor_msgs.msg import Image,CameraInfo; from nav_msgs.msg import Odometry; from tf2_msgs.msg import TFMessage; from ultralytics import YOLO
run,ppl,out=sys.argv[1:4]; r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=run+"/bag",storage_id="mcap"),rosbag2_py.ConverterOptions("",""))
def R(q): x,y,z,w=q.x,q.y,q.z,q.w; return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
O=[];F=[];Z=[];K=None;S={}
while r.has_next():
    t,d,_=r.read_next(); st=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    if t.endswith("odom"): m=D(d,Odometry); p=m.pose.pose; O.append((st(m),np.array([p.position.x,p.position.y,p.position.z]),R(p.orientation)))
    elif t.endswith("camera_info"): K=D(d,CameraInfo) if K is None else K
    elif t=="/tf_static":
        for q in D(d,TFMessage).transforms: S[q.child_frame_id]=(q.header.frame_id,np.array([q.transform.translation.x,q.transform.translation.y,q.transform.translation.z]),R(q.transform.rotation))
    elif "depth" in t: m=D(d,Image); Z.append((st(m),m))
    elif t.endswith("image_raw"): m=D(d,Image); F.append((st(m),m))
fr=F[0][1].header.frame_id; print("카메라 프레임",fr,S.get(fr)); par,ct,cR=S[fr]; ot=np.array([o[0] for o in O]); zt=np.array([z[0] for z in Z]); fx,fy,cx,cy=K.k[0],K.k[4],K.k[2],K.k[5]
def body(p):
    x,y,a,pose=p.split(","); x,y,a=float(x),float(y),math.radians(float(a)); n=np.linspace(0,1,9)
    if pose=="stand": return pose,np.stack([np.full(9,x),np.full(9,y),.1+1.5*n],1)
    u=(math.cos(a),math.sin(a)) if pose=="side" else (math.sin(a),-math.cos(a)); return pose,np.stack([x+1.55*n*u[0],y+1.55*n*u[1],np.full(9,.18)],1)
P=[body(p) for p in ppl.split(";")]; H="/home/rokey/ares-int4/"; N={"base":YOLO(H+"yolo11n.pt"),"ft":YOLO(H+"isaacpjt/models/go2_person_yolo11n.pt")}; w=csv.writer(open(out,"w")); w.writerow("t kind pose dist vis model sz conf n_false".split()); opt=cR[0,2]>.5; last=-9; nf=0
for t,m in F:
    if t-last<.4: continue                                       # 2.5 Hz 면 충분하다
    last=t; k=min(len(O)-1,np.searchsorted(ot,t-1e-4)); _,b,B=O[k]; cp=b+B@ct; cRw=B@cR; im=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3); im=cv2.cvtColor(im,cv2.COLOR_RGB2BGR) if m.encoding=="rgb8" else im.copy(); z=Z[np.abs(zt-t).argmin()][1]; dep=np.frombuffer(z.data,np.float32).reshape(z.height,-1); sx=dep.shape[1]/m.width; G=[]
    for pose,Q in P:
        c=(Q-cp)@cRw; c=c if opt else np.stack([-c[:,1],-c[:,2],c[:,0]],1); f=c[:,2]>.15; u=fx*c[:,0]/np.maximum(c[:,2],.15)+cx; v=fy*c[:,1]/np.maximum(c[:,2],.15)+cy; i=f&(u>=0)&(u<m.width)&(v>=0)&(v<m.height)
        see=[j for j in np.nonzero(i)[0] if dep[int(v[j]*sx),int(u[j]*sx)]>c[j,2]-.45]; G.append((pose,float(np.linalg.norm(Q.mean(0)[:2]-cp[:2])),len(see)/9,u,v,see))
    near=[g for g in G if g[2]>=.3 and g[1]<9]; nf+=1
    if near and len(near)*0+nf%12==0:
        g2=im.copy(); [cv2.circle(g2,(int(g[3][j]),int(g[4][j])),3,(0,255,0) if j in g[5] else (0,0,255),-1) for g in G for j in range(9) if 0<=g[3][j]<m.width and 0<=g[4][j]<m.height]; os.makedirs(out[:-4]+"_proj",exist_ok=True); cv2.imwrite(f"{out[:-4]}_proj/{t:07.2f}.jpg",g2)
    for mn,M in N.items():
        for sz in (416,640):
            R_=M.predict(im,device="cpu",imgsz=sz,classes=[0],conf=.35,verbose=False)[0].boxes; B_=list(zip(R_.xyxy.tolist(),R_.conf.tolist())); used=set()
            for g in G:
                best=0
                for j,(q,cf) in enumerate(B_):
                    ins=[q[0]-12<=g[3][s]<=q[2]+12 and q[1]-12<=g[4][s]<=q[3]+12 for s in g[5]]
                    if ins and np.mean(ins)>=.5 and (g[0]=="stand")==((q[3]-q[1])>(q[2]-q[0])*.9 or g[1]<1.5 and g[0]=="stand") or (ins and np.mean(ins)>=.5 and g[1]<1.5): used.add(j); best=max(best,cf)
                if g in near: w.writerow([round(t,2),"person",g[0],round(g[1],2),round(g[2],2),mn,sz,round(best,2),""])
            un=[j for j in range(len(B_)) if j not in used]; w.writerow([round(t,2),"frame","","","",mn,sz,"",len(un)])
            if un: os.makedirs(out[:-4]+"_false",exist_ok=True); g2=im.copy(); [cv2.rectangle(g2,tuple(map(int,B_[j][0][:2])),tuple(map(int,B_[j][0][2:])),(0,0,255),2) for j in un]; cv2.imwrite(f"{out[:-4]}_false/{mn}{sz}_{t:07.2f}.jpg",g2)
print("프레임",nf)
