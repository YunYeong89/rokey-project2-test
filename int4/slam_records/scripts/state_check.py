# state_check.py <bag 폴더> : --state-topics 녹화가 앞뒤가 맞는지 (주기, 중력, 각속도 = 자세 변화, 가속도 적분 = 속도)
import sys, glob, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message as D
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as R
b=sys.argv[1]; r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=b,storage_id="mcap" if glob.glob(b+"/*.mcap") else "sqlite3"),rosbag2_py.ConverterOptions("","")); ty={t.name:t.type for t in r.get_all_topics_and_types()}; B={}
while r.has_next():
    n,d,_=r.read_next()
    if n in("/robot1/imu","/robot1/joint_states","/robot1/ground_truth","/robot1/odom"): B.setdefault(n,[]).append(D(d,get_message(ty[n])))
T=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
for n,L in B.items():
    t=np.array([T(m) for m in L]); d=np.diff(t); print(n,len(L),"길이 %.1f초 간격 중앙 %.4f 최대 %.3f 뒤로 감 %d 같은 시각 %d"%(t[-1]-t[0],np.median(d),d.max(),(d<-1e-6).sum(),(abs(d)<1e-6).sum()))
I=B["/robot1/imu"]; t=np.array([T(m) for m in I]); a=np.array([[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z] for m in I]); w=np.array([[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z] for m in I]); q=np.array([[m.orientation.x,m.orientation.y,m.orientation.z,m.orientation.w] for m in I])
rr=R.from_quat(q); print("가속도 평균",a.mean(0).round(2),"지도 기준 평균",rr.apply(a).mean(0).round(3),"최대 |a| %.0f"%np.abs(a).max())
dr=(rr[:-1].inv()*rr[1:]).as_rotvec()*200; print("각속도와 자세 변화 상관",[round(float(np.corrcoef(dr[:,i],w[1:,i])[0,1]),3) for i in range(3)])
G=B["/robot1/ground_truth"]; gt=np.array([T(m) for m in G]); gp=np.array([[m.pose.pose.position.x,m.pose.pose.position.y] for m in G]); v=np.cumsum((rr.apply(a)-[0,0,9.81])[1:]/200,0); gv=np.gradient(gp,gt,axis=0); vv=np.array([np.interp(gt,t[1:],v[:,i]) for i in range(2)]).T; e=(vv-gv)[5:]; print("가속도 적분 속도 vs 정답 속도: 상관",[round(float(np.corrcoef(vv[5:,i],gv[5:,i])[0,1]),3) for i in range(2)],"오차 표준편차",e.std(0).round(3),"m/s")
J=B["/robot1/joint_states"][1000]; print(list(J.name),np.round(J.position,2),np.round(J.effort,1))
