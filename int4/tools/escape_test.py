#!/usr/bin/env python3
"""몸 빼기만 따로 시험: 로봇을 여러 자리 · 방향에서 책상 쪽으로 밀어 끼운 뒤 옛 방법 · 새 방법으로 빼 본다.
sim_2robots.py --area full --lidar1 ray 가 (robot1 을 그 방에 두고) 돌고 있어야 한다.  escape_test.py <old|new> <회수> <목표 x,y>"""
import math, sys, time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import LaserScan
sys.path.insert(0, str(Path(__file__).resolve().parent.parent)); from escape import escape  # noqa: E402
import threading
rclpy.init(); n = Node("escape_test"); S = dict(p=None, t=0.0, scan=None); way = []; pub = n.create_publisher(Twist, "/robot1/cmd_vel", 1)
def odom(m):
    q, p = m.pose.pose.orientation, m.pose.pose.position; S["p"] = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))); S["t"] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if not way or math.dist(way[-1], (p.x, p.y)) > .3: way.append((p.x, p.y))
n.create_subscription(Odometry, "/robot1/odom", odom, Q); n.create_subscription(LaserScan, "/robot1/scan", lambda m: S.update(scan=(m.ranges, m.angle_min, m.angle_increment)), Q); threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
def send(x, y, w): m = Twist(); m.linear.x, m.linear.y, m.angular.z = map(float, (x, y, w)); pub.publish(m)
while S["p"] is None or S["t"] < 3: time.sleep(.1)
how, N = sys.argv[1], int(sys.argv[2]); goals = [tuple(map(float, a.split(","))) for a in sys.argv[3:]]; home = S["p"][:2]; jam = win = 0
def go(g, sec, v=.7):
    """g 로 걷는다. 3초 동안 8 cm 도 못 가면 '걸림' """
    t = S["t"]; last = (t, S["p"][:2])
    while S["t"] - t < sec:
        x, y, a = S["p"]
        if math.dist((x, y), g) < .25: return "도착"
        e = math.atan2(g[1] - y, g[0] - x) - a; e = math.atan2(math.sin(e), math.cos(e)); send(v * max(0, math.cos(e)), 0, max(-.95, min(.95, 1.5 * e))); time.sleep(.05)
        if S["t"] - last[0] > 3:
            if math.dist(S["p"][:2], last[1]) < .08: return "걸림"
            last = (S["t"], S["p"][:2])
    return "시간"
for k in range(N):
    g = goals[k % len(goals)]; r = go(g, 12); x, y, a = S["p"]; print(f"{k + 1}: ({g[0]}, {g[1]}) 로 → {r} ({x:.2f}, {y:.2f}, {math.degrees(a):.0f}도)", flush=True)
    if r == "걸림":
        t = S["t"]
        while S["t"] - t < 10: send(.8, .3 * math.copysign(1, math.sin(S["t"])), .95 * math.copysign(1, math.sin(S["t"] * 1.3))); time.sleep(.05)          # 실제 사고처럼 컨트롤러가 계속 밀고 비튼다
        x, y, a = S["p"]; jam += 1; t = S["t"]; s = (x, y); print(f"    세게 끼움 ({x:.2f}, {y:.2f}, {math.degrees(a):.0f}도)", flush=True)
        if how == "new": ok = escape(lambda: S["p"], lambda: S["scan"], way, send, lambda: S["t"], time.sleep, lambda: True, lambda m: print("   ", m, flush=True))
        else:
            for c in range(8):
                u = S["t"]
                while S["t"] - u < 2.5: send(*((-.8, 0), (-.6, .6), (-.6, -.6), (.8, 0))[c % 4], 0); time.sleep(.05)
                if math.dist(S["p"][:2], s) > .6: break
            ok = math.dist(S["p"][:2], s) > .6; print(f"    옛 방법 {'성공' if ok else '실패'} {math.dist(S['p'][:2], s):.2f} m {S['t'] - t:.0f}초", flush=True)
        win += bool(ok)
    r = go(home, 12)
send(0, 0, 0); time.sleep(.3); rclpy.shutdown(); print(f"{how}: 걸림 {jam}번, 빠져나옴 {win}번", flush=True)
