#!/usr/bin/env python3
"""SLAM 을 정답과 비교해 기록한다.  slam_eval.py <저장폴더> [--map /slam/map] [--tf /slam/tf]     Ctrl+C 로 끝
  pose.csv : 0.2초마다 정답 위치 (odom = 시뮬레이터 정답) 와 SLAM 위치, 스캔 처리 지연, slam_toolbox CPU
  graph.csv: 위치 그래프의 점 · 선 수. far = 30점 넘게 떨어진 (옛날에 지나간) 점과 이은 선 수 = 되돌아온 곳을 알아본 횟수
  slam.npz, mapper.npz : 마지막 지도"""
import argparse, csv, math, sys, time
from pathlib import Path
import numpy as np, psutil, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data as Q
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--map", default="/slam/map"); ap.add_argument("--mapper", default="/map"); ap.add_argument("--tf", default="/slam/tf"); ap.add_argument("--pose", default="/slam/pose"); A, _ = ap.parse_known_args()
D = Path(A.out).expanduser(); D.mkdir(parents=True, exist_ok=True); rclpy.init(); n = rclpy.create_node("slam_eval", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)]); L = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
sec = lambda s: s.sec + s.nanosec * 1e-9; yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)); S = dict(gt=None, T=None, lag=float("nan"), nposes=0); M = {}  # noqa: E731
now = lambda: n.get_clock().now().nanoseconds * 1e-9  # noqa: E731
w = csv.writer(open(D / "pose.csv", "w", newline="", buffering=1)); w.writerow("t gx gy gyaw sx sy syaw lag cpu nposes".split()); g = csv.writer(open(D / "graph.csv", "w", newline="", buffering=1)); g.writerow("t nodes edges far".split())


def odom(m): p = m.pose.pose; S["gt"] = (sec(m.header.stamp), p.position.x, p.position.y, yaw(p.orientation))
def tf(m):
    for x in m.transforms:
        if x.child_frame_id == "robot1/odom" and x.header.frame_id in ("slam_map", "map"): t = x.transform; S["T"] = (t.translation.x, t.translation.y, yaw(t.rotation))
def pose(m): S["lag"] = now() - sec(m.header.stamp); S["nposes"] += 1
def graph(m):
    N = np.array([(x.pose.position.x, x.pose.position.y) for x in m.markers if x.type == 2]); E = np.array([(p.x, p.y) for x in m.markers for p in x.points]).reshape(-1, 2, 2); far = 0
    if len(N) and len(E): i = np.array([[np.hypot(*(N - q).T).argmin() for q in e] for e in E]); far = int((abs(i[:, 0] - i[:, 1]) > 30).sum())
    g.writerow([round(now(), 2), len(N), len(E), far])
def grid(k, m): i = m.info; M[k] = dict(g=np.array(m.data, np.int8).reshape(i.height, i.width), ox=i.origin.position.x, oy=i.origin.position.y, res=i.resolution, t=now())


n.create_subscription(Odometry, "/robot1/odom", odom, Q); n.create_subscription(TFMessage, A.tf, tf, 50); n.create_subscription(PoseWithCovarianceStamped, A.pose, pose, 10); n.create_subscription(MarkerArray, "/slam_toolbox/graph_visualization", graph, 5)
n.create_subscription(OccupancyGrid, A.map, lambda m: grid("slam", m), L); n.create_subscription(OccupancyGrid, A.mapper, lambda m: grid("mapper", m), L)
proc = None; cpu = float("nan"); tc = last = saved = 0.0


def save(): [np.savez_compressed(D / f"{k}.npz", **v) for k, v in list(M.items())]


try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.05); t = time.time()
        if t - tc > 2:
            tc = t
            try:
                if proc is None: proc = next((p for p in psutil.process_iter(["name", "cmdline"]) if (p.info["cmdline"] or [""])[0].endswith(("async_slam_toolbox_node", "/rtabmap"))), None); proc and proc.cpu_percent()
                else: cpu = proc.cpu_percent()
            except psutil.Error: proc = None
        if t - last > 0.2 and S["gt"] and S["T"]:
            last = t; st, x, y, a = S["gt"]; dx, dy, da = S["T"]; w.writerow([round(st, 2), *[round(v, 4) for v in (x, y, a, dx + x * math.cos(da) - y * math.sin(da), dy + x * math.sin(da) + y * math.cos(da), math.atan2(math.sin(a + da), math.cos(a + da)), S["lag"])], cpu, S["nposes"]])
        if t - saved > 20: saved = t; save()
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
save()
