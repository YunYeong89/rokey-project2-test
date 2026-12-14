# watch.py <run폴더> : 라이다 빈 조각, CPU 클럭 · 과열, 5초마다
import sys,time,glob,signal,rclpy,numpy as np
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data as Q
signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt)); rclpy.init(); n=rclpy.create_node("watch"); S=[]
def f(m): h=np.array(m.ranges,np.float32)>0; N=len(h)//5*5; S.append(np.roll(h,-(len(h)//2))[:N].reshape(5,-1).mean(1)<.005)
n.create_subscription(LaserScan,"/robot1/scan",f,Q); rd=lambda p:[int(open(q).read()) for q in glob.glob(p)]; o=open(sys.argv[1]+"/watch.csv","w",buffering=1); o.write("wall,cpu_mhz_max,cpu_mhz_med,temp,throttle_ms,scans,e0,e1,e2,e3,e4\n"); last=0
T=next((z for z in glob.glob("/sys/class/thermal/thermal_zone*") if "x86_pkg" in open(z+"/type").read()),None)
try:
    while True:
        rclpy.spin_once(n,timeout_sec=.1)
        if time.time()-last>5:
            last=time.time(); fr=rd("/sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq"); th=max(rd("/sys/devices/system/cpu/cpu*/thermal_throttle/package_throttle_total_time_ms")); e=np.array(S).mean(0).round(3) if S else [0]*5
            o.write(f"{last:.0f},{max(fr)//1000},{int(np.median(fr))//1000},{int(open(T+'/temp').read())//1000 if T else 0},{th},{len(S)},"+",".join(map(str,e))+"\n")
except KeyboardInterrupt: pass
