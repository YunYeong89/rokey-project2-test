import sys,rclpy,numpy as np
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data as Q
o=dict(a.split("=") for a in sys.argv[1:]); rclpy.init(args=[]); n=rclpy.create_node("xform"); p=n.create_publisher(LaserScan,"/scan_x",10)
def f(m):
    r=np.array(m.ranges,np.float32); k=int(o.get("n",1))
    if k>1: r=r[::k]; m.angle_increment*=k; m.angle_max=m.angle_min+m.angle_increment*(len(r)-1); m.time_increment*=k
    if o.get("miss")=="nan": r[(r>12)|(r<.32)]=np.nan
    if o.get("miss")=="inf": r[r>12]=np.inf
    if o.get("zero")=="nan": r[r<.32]=np.nan
    if o.get("zero")=="miss": r[r<.32]=12.5
    if "max" in o: r[(r>float(o["max"]))&(r<12.1)]=12.5
    m.ranges=r.tolist(); p.publish(m)
n.create_subscription(LaserScan,"/robot1/scan_slam",f,50)
try: rclpy.spin(n)
except BaseException: pass
