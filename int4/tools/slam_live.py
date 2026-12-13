#!/usr/bin/env python3
"""실행 중에 SLAM 위치 오차를 2초마다 보여 준다 (--slam shadow 일 때). 정답 = 시뮬레이터 odom.  slam_live.py   Ctrl+C 로 끝"""
import math, rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as Q
from tf2_msgs.msg import TFMessage
rclpy.init(); n = rclpy.create_node("slam_live"); S = {"p": None, "T": None}; E = []
yaw = lambda q: 2 * math.atan2(q.z, q.w)  # noqa: E731


def odom(m): p = m.pose.pose.position; S["p"] = (p.x, p.y)
def tf(m):
    for x in m.transforms:
        if x.child_frame_id == "robot1/odom": t = x.transform; S["T"] = (t.translation.x, t.translation.y, yaw(t.rotation))
def show():
    if not S["p"] or not S["T"]: print("SLAM 기다리는 중 (--slam shadow 로 켰는지, ROS_DOMAIN_ID 가 같은지 확인)", flush=True); return
    (x, y), (dx, dy, a) = S["p"], S["T"]; e = math.hypot(dx + x * math.cos(a) - y * math.sin(a) - x, dy + x * math.sin(a) + y * math.cos(a) - y); E.append(e)
    print(f"위치 오차 지금 {e:.3f} m | 평균 {sum(E) / len(E):.3f} | 최대 {max(E):.3f} | 방향 {abs(math.degrees(math.atan2(math.sin(a), math.cos(a)))):.2f}도 | robot1 ({x:.1f}, {y:.1f})", flush=True)


n.create_subscription(Odometry, "/robot1/odom", odom, Q); n.create_subscription(TFMessage, "/slam/tf", tf, 20); n.create_timer(2.0, show)
try: rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
