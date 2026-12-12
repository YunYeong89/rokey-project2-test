#!/usr/bin/env python3
"""읽기만 하는 감시: 임무 상태 · 이벤트 · 로봇 위치를 기록하고 임무가 끝나면 (DONE · ERROR · IDLE 복귀) 종료.
출력: 화면 + <out>.jsonl. t = 실제 시각, sim = 브리지 odom stamp [s]."""
import argparse, json, math, time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
ap = argparse.ArgumentParser(); ap.add_argument("--out", default="/home/rokey/ares_logs/int1_monitor.jsonl")
ap.add_argument("--max-wait", type=float, default=7200); a = ap.parse_args()
R = ("robot1", "robot2")


class M(Node):
    def __init__(self):
        super().__init__("int1_monitor")
        self.f = open(a.out, "w", encoding="utf-8"); self.state = None; self.ran = False; self.end_at = None
        self.sim = None; self.pose = {r: None for r in R}; self.n = {r: 0 for r in R}; self.cmd = {r: (0., 0.) for r in R}
        self.create_subscription(String, "/mission/state", self.on_state, 10)
        self.create_subscription(String, "/mission/events", self.on_event, 50)
        for r in R:
            self.create_subscription(Odometry, f"/{r}/odom", lambda m, r=r: self.on_odom(r, m), qos_profile_sensor_data)
            self.create_subscription(Twist, f"/{r}/cmd_vel", lambda m, r=r: self.cmd.__setitem__(r, (m.linear.x, m.angular.z)), 10)
            self.create_subscription(String, f"/{r}/follow_status", lambda m, r=r: self.on_follow(r, m.data), 10)
        self.follow = {r: None for r in R}
        self.create_timer(1.0, self.tick)

    def w(self, kind, echo=True, **k):
        d = {"t": round(time.time(), 2), "sim": self.sim, "kind": kind, **k}
        self.f.write(json.dumps(d, ensure_ascii=False) + "\n"); self.f.flush()
        if echo:
            print(time.strftime("%H:%M:%S"), f"sim {self.sim if self.sim is not None else -1:.1f}", kind, *k.values(), flush=True)

    def on_state(self, m):
        if m.data == self.state: return
        self.state = m.data; self.w("state", state=m.data)
        if m.data not in ("IDLE", "DONE", "ERROR"): self.ran = True; self.end_at = None
        elif self.ran: self.end_at = time.time() + 5.0

    def on_event(self, m):
        try: e = json.loads(m.data)
        except ValueError: return
        self.w("event", robot=e.get("robot"), level=e.get("kind"), text=e.get("text"))

    def on_follow(self, r, s):
        if s != self.follow[r]: self.follow[r] = s; self.w("follow", False, robot=r, status=s)

    def on_odom(self, r, m):
        st = m.header.stamp; self.sim = st.sec + st.nanosec * 1e-9; self.n[r] += 1
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose[r] = [round(p.x, 2), round(p.y, 2), round(p.z, 2), round(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)), 2)]

    def tick(self):
        self.w("odom", False, pose=self.pose, hz=self.n, cmd=self.cmd); self.n = {r: 0 for r in R}


rclpy.init(); n = M(); t0 = time.time()
print("감시 시작 (출동을 기다리는 중)", flush=True)
try:
    while rclpy.ok() and time.time() - t0 < a.max_wait and not (n.end_at and time.time() > n.end_at):
        rclpy.spin_once(n, timeout_sec=0.2)
except KeyboardInterrupt: pass
print("감시 끝:", n.state, flush=True)
