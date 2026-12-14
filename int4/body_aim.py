"""E35 의 E · F: 걸으면서 몸 (앞 카메라) 을 어디로 돌릴지 정해 /robot1/body_aim (Float32MultiArray [지도 방향 rad, 시각]) 으로 낸다. controller (t1_nodes.py) 가 옆걸음을 섞어 따른다.
E 는 scope_explorer.py 가 unseen() 으로 계산한다. F 는 이 파일을 노드로 띄운다: 라이다 사람 크기 덩어리가 카메라 시야 밖이면 1초 본다."""
import math
import numpy as np


def unseen(full, eye, ox, oy, res, pose, half, rng=3.0, side=150, need=.8):
    """카메라 시야 밖 (half ~ side 도), 벽에 안 가리고 비어 있는데 아직 못 본 바닥이 넓은 쪽 → 지도 방향, 없으면 None. full: 지도 (0 빈칸, 100 벽, -1 모름)"""
    x, y, a = pose; b = np.arange(-side, side + 1, 5); t = a + np.deg2rad(b); r = np.arange(.4, rng, .1)[:, None]; h, w = full.shape; j = ((x + r * np.cos(t) - ox) / res).astype(int).clip(0, w - 1); i = ((y + r * np.sin(t) - oy) / res).astype(int).clip(0, h - 1); ok = np.cumsum(full[i, j] >= 90, 0) == 0
    g = ((ok & ~eye[i, j]) * r).sum(0) * .1 * math.radians(5); g[np.abs(b) < half - 5] = 0; L, R = g[b < 0].sum(), g[b > 0].sum(); s = L if L > R else R
    if s < need: return None
    m = (b < 0) if L > R else (b > 0); return float(a + math.radians((g * b)[m].sum() / g[m].sum()))


def main():
    import csv, os, time
    import rclpy
    from pathlib import Path
    from rclpy.qos import qos_profile_sensor_data as Q
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32MultiArray
    from tf2_ros import Buffer, TransformListener
    from people_lidar import blobs
    rclpy.init(); n = rclpy.create_node("body_aim"); B = Buffer(); TransformListener(B, n); pub = n.create_publisher(Float32MultiArray, "/robot1/body_aim", 2); D = []; now = [None, 0.0]; w = csv.writer(open(Path(os.path.expanduser(os.environ["INT4_OUT"])) / "blobs.csv", "w", buffering=1)); w.writerow("t x y width bearing state ms".split()); HALF = 55

    def scan(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; c = time.perf_counter(); S = blobs(m.ranges, m.angle_min, m.angle_increment); ms = 1e3 * (time.perf_counter() - c)
        try: q = B.lookup_transform("map", "robot1/base", Time()).transform
        except Exception: return
        a = math.atan2(2 * (q.rotation.w * q.rotation.z + q.rotation.x * q.rotation.y), 1 - 2 * (q.rotation.y ** 2 + q.rotation.z ** 2)); x, y = q.translation.x, q.translation.y; new = []
        for u, v, wd in S:
            p = (x + u * math.cos(a) - v * math.sin(a), y + u * math.sin(a) + v * math.cos(a)); b = math.degrees(math.atan2(v, u)); k = next((e for e in D if math.dist(e["p"], p) < .5), None)
            if k is None: k = dict(p=p, n=0, seen=0.0, d=9.0); D.append(k)
            k["n"] += 1; k["p"], k["d"] = p, math.hypot(u, v); state = "볼것"
            if abs(b) < HALF: k["seen"] += .1; state = "시야안"
            if k["seen"] >= 1.0: state = "봤음"
            if state == "볼것" and k["n"] >= 3 and abs(b) < 150 and k["d"] < 4: new.append(k)
            w.writerow([f"{t:.2f}", *(f"{e:.2f}" for e in (*p, wd, b)), state, f"{ms:.2f}"])
        if now[0] and (now[0]["seen"] >= 1.0 or t - now[1] > 3.5): now[0]["seen"] = 9.0; now[0] = None          # 1초 봤거나 3.5초 안에 못 돌아보면 그만
        if now[0] is None and new: now[0], now[1] = min(new, key=lambda e: e["d"]), t
        if now[0]: pub.publish(Float32MultiArray(data=[math.atan2(now[0]["p"][1] - y, now[0]["p"][0] - x)]))
    n.create_subscription(LaserScan, "/robot1/scan_slam", scan, Q)
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass


if __name__ == "__main__": main()
