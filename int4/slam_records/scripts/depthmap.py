# depthmap.py <run> <out> : 기록된 깊이 + 정답 위치로 매퍼의 깊이 층을 다시 쌓는다. 시각을 0, -1, -2.. 프레임 밀어 본다. 실제 매퍼 지도와 벽 수를 비교
import sys,numpy as np,cv2,rosbag2_py
from rclpy.serialization import deserialize_message as D
from sensor_msgs.msg import Image; from nav_msgs.msg import Odometry
run,out=sys.argv[1:3]; r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=run+'/bag',storage_id='mcap'),rosbag2_py.ConverterOptions('','')); r.set_filter(rosbag2_py.StorageFilter(topics=['/robot1/camera/depth/image_raw','/robot1/odom']))
X0,X1,Y0,Y1=-20.,12.,-8.,12.; W,H=640,400; O=[]; F=[]; A=np.radians(18); C=np.array([[0,-np.sin(A),np.cos(A)],[-1,0,0],[0,-np.cos(A),-np.sin(A)]]); fx=fy=11/20.955*320; 
v,u=np.mgrid[0:240:3,0:320:3]; arr=[]
while r.has_next():
    t,d,tw=r.read_next()
    if t.endswith('odom'):
        m=D(d,Odometry); p=m.pose.pose; q=p.orientation; O.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,p.position.z,q.x,q.y,q.z,q.w)); tl=tw
    else: m=D(d,Image); s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9; F.append((s,np.frombuffer(m.data,np.float32).reshape(240,320)[v,u].copy())); arr.append(O[-1][0]-s if O else 0)
O=np.array(O); arr=np.array(arr); print('깊이',len(F),'장, 도착할 때 최신 위치 - 깊이 시각: 중앙 %.3f 최대 %.3f 초, 음수(위치가 늦게 옴) %.1f%%'%(np.median(arr),arr.max(),100*(arr<0).mean()))
def rot(q): x,y,z,w=q; return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
res={}
for sh in (0.0,-0.021,-0.043,-0.064,-0.1,0.021):
    lo=np.zeros(W*H,np.float32)
    for s,d in F:
        k=min(len(O)-1,np.searchsorted(O[:,0],s+sh-1e-4)); _,x,y,z,*q=O[k]; R=rot(q)
        if R[2,2]<.97: continue
        ok=np.isfinite(d)&(d>=.2)&(d<=2.8); Z=d[ok]; b=C@np.vstack(((u[ok]-160)*Z/fx,(v[ok]-120)*Z/fy,Z))+np.array([[.32],[0],[.06]]); w=R@b+np.array([[x],[y],[z]]); n=(w[0]-x)**2+(w[1]-y)**2>.09
        f=((w[1]-Y0)/.05).astype(int).clip(0,H-1)*W+((w[0]-X0)/.05).astype(int).clip(0,W-1); h=w[2]
        tall=np.bincount(f[n&(h>=.24)&(h<=1.65)],minlength=W*H)>=2; fl=(np.bincount(f[n&(h>=-.1)&(h<.07)],minlength=W*H)>=2)&~(np.bincount(f[n&(h>=.12)&(h<=1.65)],minlength=W*H)>=2)
        lo[tall]=np.minimum(lo[tall]+1.35,4.5); lo[fl]=np.maximum(lo[fl]-.5,-3.5)
    res[sh]=(lo>=1.15).reshape(H,W); print('시각 %+.3f s: 높은 장애물 칸 %d'%(sh,res[sh].sum()))
z=np.load(run+'/mapper.npz'); g=z['g']; print('실제 매퍼 벽 칸',(g>=90).sum())
def pic(m): im=np.full((H,W,3),240,np.uint8); im[m]=0; return cv2.resize(im[::-1],None,fx=3,fy=3,interpolation=0)
best=min(res,key=lambda k:res[k].sum()); cv2.imwrite(out,np.vstack((pic(res[0.0]),np.full((6,W*3,3),(0,0,255),np.uint8),pic(g>=90) if g.shape==(H,W) else pic(res[best]),np.full((6,W*3,3),(0,0,255),np.uint8),pic(res[best]))))
