# overlap.py <run...> : 같은 주행에서 잰 RTX 라이다 (/robot1/scan) 와 광선 라이다 (/robot1/scan_slam) 를 정답 위치로 지도에 쌓아 비교. 한쪽에만 보이는 물체 = 충돌 모양이 없거나 (RTX 만) 화면에 안 보이는 것 (광선만)
import sys,os,numpy as np,cv2,rosbag2_py; sys.path.insert(0,"/home/rokey/ares-int4/int4/slam_records/scripts")
from rec_lib import *; from matplotlib.lines import Line2D
from rclpy.serialization import deserialize_message as D
from sensor_msgs.msg import LaserScan; from nav_msgs.msg import Odometry
X0,X1,Y0,Y1=-13.,10.,-3.5,11.; R_=.05; W,H=int((X1-X0)/R_),int((Y1-Y0)/R_); A=np.zeros((H,W),int); B=np.zeros((H,W),int); dif=[]; one=None
for run in sys.argv[1:]:
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=run+'/bag',storage_id='mcap'),rosbag2_py.ConverterOptions('','')); r.set_filter(rosbag2_py.StorageFilter(topics=['/robot1/scan','/robot1/scan_slam','/robot1/odom','/robot2/odom'])); O=[]; O2=[]; S=[]; T=[]
    while r.has_next():
        t,d,_=r.read_next()
        if t.endswith('odom'):
            m=D(d,Odometry); p=m.pose.pose; q=p.orientation; (O if 'robot1' in t else O2).append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,p.position.z,q.x,q.y,q.z,q.w))
        else: m=D(d,LaserScan); (T if t.endswith('slam') else S).append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.angle_min,m.angle_increment,np.array(m.ranges,np.float32)))
    O=np.array(O); O2=np.array(O2); tt=np.array([s[0] for s in T])
    def world(s,flat,w2=.5):
        t,a0,da,g=s; k=min(len(O)-1,np.searchsorted(O[:,0],t-1e-4)); _,x,y,z,qx,qy,qz,qw=O[k]; R=np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)],[2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)],[2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy)]])
        ok=np.isfinite(g)&(g>.32)&(g<8); a=a0+np.arange(len(g))[ok]*da; yaw=np.arctan2(R[1,0],R[0,0])
        if flat: w=np.vstack((x+g[ok]*np.cos(a+yaw),y+g[ok]*np.sin(a+yaw),np.full(ok.sum(),.47)))
        else: w=R@np.vstack((g[ok]*np.cos(a),g[ok]*np.sin(a),np.full(ok.sum(),.14)))+np.array([[x],[y],[z]])
        o=O2[min(len(O2)-1,np.searchsorted(O2[:,0],t))]; k=(np.hypot(w[0]-o[1],w[1]-o[2])>w2)&(w[2]>.38)&(w[2]<.56); return w[:,k],(x,y,yaw)
    def add(M,w): u=((w[0]-X0)/R_).astype(int); v=((w[1]-Y0)/R_).astype(int); e=(u>=0)&(v>=0)&(u<W)&(v<H); k=np.unique(v[e]*W+u[e]); M.ravel()[k]+=1
    for s in S:
        w,p=world(s,False); add(A,w); j=np.abs(tt-s[0]).argmin()
        if abs(tt[j]-s[0])<.03:
            w2,_=world(T[j],True)
            if w.shape[1]>1200 and w2.shape[1]>400:
                h1=np.degrees(np.arctan2(w[1]-p[1],w[0]-p[0])).round().astype(int)%360; h2=np.degrees(np.arctan2(w2[1]-p[1],w2[0]-p[0])).round().astype(int)%360; a1=np.full(360,np.nan); a2=a1.copy(); d1,d2=np.hypot(w[0]-p[0],w[1]-p[1]),np.hypot(w2[0]-p[0],w2[1]-p[1])
                for h in range(360):
                    if (h1==h).any(): a1[h]=np.median(d1[h1==h])
                    if (h2==h).any(): a2[h]=np.median(d2[h2==h])
                dif.append(a1-a2)
                if one is None or w.shape[1]>one[0].shape[1]: one=(w,w2,p)
    for s in T: add(B,world(s,True)[0])
d=np.concatenate(dif); d=d[np.isfinite(d)]; print('같은 때 같은 방향 (1도) 거리 차이: 표본 %d, 중앙 %.3f m, |차이| 0.05 m 안 %.1f%%, 0.1 m 안 %.1f%%, 0.3 m 넘음 %.1f%%'%(len(d),np.median(d),100*(abs(d)<.05).mean(),100*(abs(d)<.1).mean(),100*(abs(d)>.3).mean()))
a,b=(A>=8),(B>=8); K=np.ones((7,7),np.uint8); only_r=a&~cv2.dilate((B>=2).astype(np.uint8),K).astype(bool); only_p=b&~cv2.dilate((A>=2).astype(np.uint8),K).astype(bool)
print('RTX 벽 칸 %d, 광선 벽 칸 %d | RTX 에만 %d (%.1f%%), 광선에만 %d (%.1f%%)'%(a.sum(),b.sum(),only_r.sum(),100*only_r.sum()/a.sum(),only_p.sum(),100*only_p.sum()/b.sum()))
for nm,m in (('RTX 에만',only_r),('광선에만',only_p)):
    n,L_,S_,C=cv2.connectedComponentsWithStats(cv2.dilate(m.astype(np.uint8),np.ones((5,5),np.uint8)),connectivity=8)
    c=[(int((m&(L_==i)).sum()),round(X0+C[i][0]*R_,1),round(Y0+C[i][1]*R_,1)) for i in range(1,n)]; print(nm,'큰 덩어리 (칸, x, y):',sorted(c,reverse=True)[:12])
f,ax=plt.subplots(1,2,figsize=(19,8),gridspec_kw=dict(width_ratios=[1,1.25])); w,w2,p=one; x=ax[0]; x.scatter(w[0],w[1],s=4,c=BL,label="RTX 라이다"); x.scatter(w2[0],w2[1],s=14,facecolors="none",edgecolors=OR,lw=.8,label="광선 라이다"); x.plot(p[0],p[1],"k^",ms=10); x.set_aspect("equal"); x.legend(loc="upper left",fontsize=12); x.set_title("같은 순간의 한 바퀴"); x.set_xlabel("x [m]"); x.set_ylabel("y [m]")
im=np.ones((H,W,3)); im[a|b]=.75; im[a&cv2.dilate(b.astype(np.uint8),K).astype(bool)]=.35; im[cv2.dilate(only_r.astype(np.uint8),np.ones((2,2),np.uint8))>0]=matplotlib.colors.to_rgb(BL); im[cv2.dilate(only_p.astype(np.uint8),np.ones((2,2),np.uint8))>0]=matplotlib.colors.to_rgb(OR); x=ax[1]; x.imshow(im,origin="lower",extent=(X0,X1,Y0,Y1),interpolation="nearest"); x.grid(False); x.set_title("주행 전체에 쌓은 벽"); x.legend(handles=[Line2D([],[],marker="s",ls="",color=c,label=l) for c,l in (("#595959","둘 다"),(BL,"RTX 에만"),(OR,"광선에만"))],loc="lower left",fontsize=12); x.set_xlabel("x [m]")
for nm,q in (("사람",(0,.8)),("사람",(5.5,3.2)),("사람",(-4,-.5))): x.annotate(nm,q,(q[0]+.6,q[1]+.9),fontsize=12,arrowprops=dict(arrowstyle="-",color="k")); c=(int((q[1]-Y0)/R_),int((q[0]-X0)/R_)); s=np.s_[c[0]-8:c[0]+9,c[1]-8:c[1]+9]; print(nm,q,'RTX 칸',int((A[s]>=4).sum()),'광선 칸',int((B[s]>=4).sum()))
os.makedirs(os.path.expanduser("~/ares_media/int4night2"),exist_ok=True); plt.tight_layout(); plt.savefig(os.path.expanduser("~/ares_media/int4night2/S3_scan_overlap.png"),dpi=90)
