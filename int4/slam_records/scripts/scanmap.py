# scanmap.py <run> <out.png> [x0 x1 y0 y1] : 기록된 /robot1/scan 만으로 (정확한 시각의 정답 위치) 벽을 찍어, 매퍼 지도의 가짜 벽이 라이다 때문인지 본다
import sys,numpy as np,cv2,rosbag2_py
from rclpy.serialization import deserialize_message as D
from sensor_msgs.msg import LaserScan; from nav_msgs.msg import Odometry
run,out=sys.argv[1:3]; B=list(map(float,sys.argv[3:7])) or [-13,-2,-5,4]
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=run+'/bag',storage_id='mcap'),rosbag2_py.ConverterOptions('','')); r.set_filter(rosbag2_py.StorageFilter(topics=['/robot1/scan','/robot1/odom']))
O=[];S=[]
while r.has_next():
    t,d,_=r.read_next()
    if t.endswith('odom'):
        m=D(d,Odometry); p=m.pose.pose; q=p.orientation; O.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,p.position.z,q.x,q.y,q.z,q.w))
    else:
        m=D(d,LaserScan); S.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.angle_min,m.angle_increment,np.array(m.ranges,np.float32)))
O=np.array(O); print('odom',len(O),'scan',len(S)); H=np.zeros((int((B[3]-B[2])/.05),int((B[1]-B[0])/.05)),np.int32); first=np.full(H.shape,1e9)
for t,a0,da,rg in S:
    k=np.searchsorted(O[:,0],t); 
    if k>=len(O): continue
    _,x,y,z,qx,qy,qz,qw=O[k]; R=np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)],[2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)],[2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy)]])
    i=np.arange(0,len(rg),max(1,len(rg)//720)); g=rg[i]; ok=np.isfinite(g)&(g>.32)&(g<11.85); a=a0+i[ok]*da; w=R@np.vstack((g[ok]*np.cos(a),g[ok]*np.sin(a),np.full(ok.sum(),.14)))+np.array([[x],[y],[z]]); w=w[:,w[2]>.3]
    u=((w[0]-B[0])/.05).astype(int); v=((w[1]-B[2])/.05).astype(int); e=(u>=0)&(v>=0)&(u<H.shape[1])&(v<H.shape[0]); np.add.at(H,(v[e],u[e]),1); first[v[e],u[e]]=np.minimum(first[v[e],u[e]],t)
im=np.full((*H.shape,3),240,np.uint8); im[H>=1]=(200,200,120); im[H>=2]=(0,120,255); im[H>=6]=(0,0,0); cv2.imwrite(out,cv2.resize(im[::-1],None,fx=5,fy=5,interpolation=0)); np.savez_compressed(out.replace('.png','.npz'),H=H,first=first)
