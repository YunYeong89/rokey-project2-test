# seeppl.py <이름> <초> "x,y;..." : 켜진 시뮬에서 사람 둘레 0.6 m 의 RTX 점과 광선 점 (지도 좌표) 을 모아 그린다
import sys,time,math,rclpy,numpy as np,os; sys.path.insert(0,"/home/rokey/ares-int4/int4/slam_records/scripts"); from rec_lib import *
from sensor_msgs.msg import LaserScan; from nav_msgs.msg import Odometry; from rclpy.qos import qos_profile_sensor_data as Q
P=[tuple(map(float,p.split(",")[:2])) for p in sys.argv[3].split(";")]; rclpy.init(); n=rclpy.create_node("seeppl"); o=[None]; C={"/robot1/scan":[],"/robot1/scan_ray":[]}
def od(m): q=m.pose.pose.orientation; o[0]=(m.pose.pose.position.x,m.pose.pose.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2)))
def sc(k,m):
    if not o[0]: return
    r=np.array(m.ranges); ok=np.isfinite(r)&(r>.3)&(r<12); a=m.angle_min+np.arange(len(r))*m.angle_increment+o[0][2]; C[k].append(np.stack((o[0][0]+r[ok]*np.cos(a[ok]),o[0][1]+r[ok]*np.sin(a[ok])),1))
n.create_subscription(Odometry,"/robot1/odom",od,Q); [n.create_subscription(LaserScan,k,lambda m,k=k:sc(k,m),Q) for k in C]; t=time.time()
while time.time()-t<float(sys.argv[2]): rclpy.spin_once(n,timeout_sec=.05)
f,ax=plt.subplots(1,len(P),figsize=(6*len(P),6),squeeze=False)
for x,p in zip(ax[0],P):
    s=f"사람 ({p[0]}, {p[1]})"
    for (k,v),c,l in zip(C.items(),(BL,OR),("RTX","광선")):
        w=np.concatenate(v) if v else np.zeros((0,2)); w=w[np.hypot(w[:,0]-p[0],w[:,1]-p[1])<1.1]; x.scatter(w[:,0],w[:,1],s=8,c=c,label=l,alpha=.5); s+=f"  {l} {len(w)/max(1,len(v)):.0f}점"
    x.set_title(s,fontsize=13); x.set_aspect("equal"); x.legend(); print(s)
plt.tight_layout(); plt.savefig(os.path.expanduser(f"~/ares_media/int4night2/{sys.argv[1]}.png"),dpi=80)
