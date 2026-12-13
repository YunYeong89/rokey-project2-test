#!/usr/bin/env python3
"""머리 카메라 (--head-cam) 로 사람 찾기. RGB 만 쓴다: 박스 아래쪽이 바닥에 닿는다고 보고 카메라 높이로 거리를 구한다 (깊이가 없다).

    head_people.py --weights yolo.pt [--imgsz 640] [--confidence 0.35]
받는 것: /robot1/head/image_raw, /robot1/head/pose (찍은 순간의 카메라 자리, 광학 좌표), /map (벽 너머로 잡힌 것 거르기), /robot2/odom (보급로봇 거르기)
내는 것: /detected_people_head (형식은 /detected_people 과 같고 id 는 1001부터), /robot1/head/look (사람이 보이면 그쪽을 보라고), /robot1/head/image_annotated
"""
import argparse, json, math, os, time
import cv2, numpy as np, rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data as Q
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from ultralytics import YOLO

ap = argparse.ArgumentParser(); ap.add_argument("--weights", required=True); ap.add_argument("--imgsz", type=int, default=640); ap.add_argument("--confidence", type=float, default=0.35); ap.add_argument("--max-range", type=float, default=6.0); A, ros = ap.parse_known_args()
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def rot(q): x, y, z, w = q.x, q.y, q.z, q.w; return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])  # noqa: E702


class Head(Node):
    def __init__(self):
        super().__init__("head_people"); self.yolo = YOLO(A.weights); self.cls = [k for k, v in self.yolo.names.items() if v.lower() == "person"]; self.pose = {}; self.map = None; self.r2 = None; self.P = []; self.n = 0; self.ms = []; self.f = open(os.path.expanduser(os.environ.get("INT4_OUT", "~/ares_logs/int4")) + "/yolo_head.csv", "w", buffering=1); self.f.write("t,kind,conf,a,b,c,d\n")
        self.tf = Buffer(); self.tl = TransformListener(self.tf, self); s = self.create_subscription
        s(PoseStamped, "/robot1/head/pose", self.on_pose, 10); s(Image, "/robot1/head/image_raw", self.on_img, 1); s(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), LATCH); s(Odometry, "/robot2/odom", lambda m: setattr(self, "r2", (m.pose.pose.position.x, m.pose.pose.position.y)), Q)
        self.pub = self.create_publisher(String, "/detected_people_head", LATCH); self.look = self.create_publisher(PointStamped, "/robot1/head/look", 2); self.ann = self.create_publisher(Image, "/robot1/head/image_annotated", 1); self.get_logger().info("머리 카메라 사람 찾기 준비")

    def on_pose(self, m):
        self.pose[(m.header.stamp.sec, m.header.stamp.nanosec)] = m
        while len(self.pose) > 30: self.pose.pop(next(iter(self.pose)))

    def clear(self, a, b):
        """a 에서 b 앞 0.5 m 까지 벽 · 큰 물체가 없나"""
        m = self.map
        if m is None: return True
        g = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width); d = math.dist(a, b); L = np.linspace(0, max(0.0, 1 - 0.5 / max(d, .5)), max(2, int(d / 0.05))); u = ((a[0] + (b[0] - a[0]) * L - m.info.origin.position.x) / m.info.resolution).astype(int).clip(0, m.info.width - 1); v = ((a[1] + (b[1] - a[1]) * L - m.info.origin.position.y) / m.info.resolution).astype(int).clip(0, m.info.height - 1)
        return (g[v, u] >= 90).sum() <= 2

    def on_img(self, m):
        c = self.pose.get((m.header.stamp.sec, m.header.stamp.nanosec))
        if c is None: return
        im = cv2.cvtColor(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR); t = time.time(); b = self.yolo.predict(im, device="cpu", imgsz=A.imgsz, classes=self.cls, conf=A.confidence, verbose=False)[0].boxes; self.ms.append(1e3 * (time.time() - t)); self.n += 1
        R = rot(c.pose.orientation); o = np.array([c.pose.position.x, c.pose.position.y, c.pose.position.z]); f = 11.0 / 20.955 * m.width; new = False; aim = None
        try: T = self.tf.lookup_transform("map", c.header.frame_id, rclpy.time.Time()).transform; RT, tt = rot(T.rotation), np.array([T.translation.x, T.translation.y, T.translation.z])
        except Exception: return
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; self.f.write(f"{ts:.2f},frame,,,,,\n")
        for (x0, y0, x1, y1), cf in zip(b.xyxy.tolist(), b.conf.tolist()):
            ray = R @ np.array([((x0 + x1) / 2 - m.width / 2) / f, (y1 - m.height / 2) / f, 1.0]); cv2.rectangle(im, (int(x0), int(y0)), (int(x1), int(y1)), (0, 200, 255), 2); txt = f"{cf:.2f}"
            if y1 < m.height - 4 and ray[2] < -0.03:          # 박스 아래가 화면에서 잘렸으면 거리를 모른다
                d = -o[2] / ray[2]; p = o + ray * d; h = math.hypot(*(p - o)[:2]); p = p + (p - o) / max(h, .1) * 0.2; w = RT @ np.array([p[0], p[1], 0.0]) + tt; a = RT @ o + tt; txt += f" {h:.1f}m"
                self.f.write(f"{ts:.2f},at,{cf:.2f},{w[0]:.2f},{w[1]:.2f},,\n")
                if 0.5 < h < A.max_range and self.clear(a[:2], w[:2]) and not (self.r2 and math.dist(self.r2, w[:2]) < 1.2):
                    e = min(self.P, key=lambda q: math.dist(q["xy"], w[:2]), default=None)
                    if e is None or math.dist(e["xy"], w[:2]) > 1.2: e = dict(id=1001 + len(self.P), xy=(float(w[0]), float(w[1])), hits=0, conf=0.0, w=0.0); self.P.append(e)
                    k = 1.0 / h; e["xy"] = tuple(float((q * e["w"] + r * k) / (e["w"] + k)) for q, r in zip(e["xy"], w[:2])); e["w"] = min(e["w"] + k, 4.0); e["hits"] += 1; e["conf"] = max(e["conf"], cf); new = True
                    if e["hits"] < 5 and (aim is None or cf > aim[0]): aim = (cf, p)
            cv2.putText(im, txt, (int(x0), max(12, int(y0) - 4)), 0, .42, (0, 200, 255), 1)
        if aim: q = PointStamped(); q.header = c.header; q.point.x, q.point.y = float(aim[1][0]), float(aim[1][1]); self.look.publish(q)          # 몇 번 더 확인할 때까지만 고정하고, 확인되면 다시 훑는다
        self.ann.publish(Image(header=m.header, width=m.width, height=m.height, encoding="bgr8", step=m.width * 3, data=im.tobytes()))
        if new:
            self.pub.publish(String(data=json.dumps([dict(id=e["id"], map_x=round(e["xy"][0], 3), map_y=round(e["xy"][1], 3), confidence=round(e["conf"], 3), hits=e["hits"]) for e in self.P if e["hits"] > 1])))
            for e in self.P:
                if e["hits"] == 2 and not e.get("said"): e["said"] = True; self.get_logger().info(f"[HEAD] 사람 {e['id']} ({e['xy'][0]:.2f}, {e['xy'][1]:.2f}) 신뢰도 {e['conf']:.2f}")
        if self.n % 100 == 0: self.get_logger().info(f"[HEAD] {self.n}장, YOLO 중앙 {np.median(self.ms[-100:]):.0f} ms")


rclpy.init(args=ros); n = Head()
try: rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
