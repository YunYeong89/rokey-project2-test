import sys,time,rclpy,numpy as np
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data as Q
rclpy.init(); n=rclpy.create_node("slice"); S=[]; n.create_subscription(LaserScan,"/robot1/scan",lambda m:S.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,np.array(m.ranges))),Q); p=n.create_publisher(Twist,"/robot1/cmd_vel",5)
t0=time.time(); last=0
while time.time()-t0<float(sys.argv[2]):
    rclpy.spin_once(n,timeout_sec=.02)
    if time.time()-last>.1: last=time.time(); m=Twist(); m.angular.z=0.8; p.publish(m)
t=np.array([s[0] for s in S]); N=len(S[0][1]); h=np.stack([np.roll(s[1]>0,-(N//2)) for s in S]).reshape(len(S),5,N//5).mean(2); e=h<.005
print(sys.argv[1],"스캔",len(S),"빔",N,"시간 %.1f초"%(t[-1]-t[0]),"| 맞음 비율(조각별)",h.mean(0).round(2),"| 빈 조각 비율",e.mean(0).round(2))
