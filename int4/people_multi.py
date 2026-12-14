"""E35: 여러 카메라에서 최신 그림을 번갈아 1장씩 YOLO 에 넣는다 (t1_nodes.py people 이 INT4_PERCEP 이 있을 때 쓴다). 거리 계산 · 같은 사람 합치기는 원본 HospitalPersonMapper 그대로.
깊이 카메라: A D E F (앞 1대), B1 B2 (좌우 각자). 깊이 없음 → 라이다: G, C1, C2. 라이다는 높이 0.47 m 한 줄이라, 그 아래를 보는 화소는 바닥에 닿는 거리와 비교해 가까운 쪽을 쓴다.
yolo.csv 에 본 화면 (frame), 박스 (box, 몸 기준 방향 b0 ~ b1 도), 좌표 (at) 를 모두 남긴다."""
import math, os, threading
from pathlib import Path
import cv2, numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data as Q
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
import camrig as C
OUT = Path(os.path.expanduser(os.environ.get("INT4_OUT", "~/ares_logs/int4"))); KIND = os.environ.get("INT4_PERCEP", "")
LIDAR_Z, FLOOR = 0.14, -0.38          # 몸 기준 라이다 · 바닥 높이


def lidar_depth(cam, r, a0, da, R=None):
    """라이다 한 바퀴 → 그 카메라의 깊이 그림 (평면 카메라는 Z, 어안은 광선 길이)"""
    if not hasattr(cam, "grid"):
        v, u = np.mgrid[0:cam.h:2, 0:cam.w:2] + .5; d = cam.rays(u, v); h = np.hypot(d[..., 0], d[..., 1]); cam.grid = (np.arctan2(d[..., 1], d[..., 0]), np.maximum(h, 1e-3), np.where(d[..., 2] < -.02, (FLOOR - cam.at[2]) / np.minimum(d[..., 2], -.02), np.inf), np.ones_like(h) if cam.fish else d @ cam.R[:, 2])
    b, h, fl, k = cam.grid; i = np.round((b - a0) / da).astype(int) % len(r); d = np.where(np.isfinite(r) & (r > .2), r, np.inf)[i] / h; z = np.minimum(d, fl) * k; return cv2.resize(np.where(np.isfinite(z) & (z < 60), z, np.nan).astype(np.float32), (cam.w, cam.h), interpolation=cv2.INTER_NEAREST)


def floor_cap(cam, z, b):
    """라이다 높이 (0.47 m) 보다 낮게 누운 사람은 라이다가 위로 지나가 뒤쪽 벽 거리가 나온다 → 박스 아래 끝이 바닥에 닿는 거리보다 멀 수 없게 깊이 그림을 그 자리에서 고친다"""
    d = cam.rays([(b[0] + b[2]) / 2], [min(b[3], cam.h - 1)])[0]
    if d[2] > -.03: return
    t = (FLOOR - cam.at[2]) / d[2] + .15; y0, y1, x0, x1 = (max(0, int(v)) for v in (b[1], b[3] + 1, b[0], b[2] + 1)); p = z[y0:y1, x0:x1]; k = 1.0 if cam.fish else float(d @ cam.R[:, 2]); p[:] = np.where(np.isfinite(p), np.minimum(p, t * k), t * k)


def make(Base, yolo):
    class Multi(Base):
        def __init__(self, *a, **k):
            super().__init__(*a, **k); self.slot = {}; self.turnno = 0; self.f = open(OUT / "yolo.csv", "w", buffering=1); self.f.write("t,cam,kind,conf,a,b,c,d,b0,b1\n"); self.cam = None; self.scan = None; self.pan = 0.0; g = MutuallyExclusiveCallbackGroup(); lk = self.lk = threading.Lock(); self.bx = 0
            front = C.Cam("front", C.turn(0)); self.order = {"B": [C.LEFT, C.RIGHT], "G": [C.LEFT, C.RIGHT]}.get(KIND[0], C.VIEWS if KIND == "C2" else [C.FISH] if KIND == "C1" else [front]); self.many = KIND[0] in "BGC"
            if KIND == "D": self.create_subscription(TFMessage, "/tf", self.on_tf, 20)
            if not self.many: return
            self.lidar = KIND[0] in "GC"; st = TFMessage()
            if self.lidar: self.create_subscription(LaserScan, "/robot1/scan_slam", lambda m: setattr(self, "scan", m), Q)
            if KIND == "C2":
                self.maps = [C.lut(C.FISH, v)[:2] for v in C.VIEWS]; from tf2_ros import StaticTransformBroadcaster; self.stb = StaticTransformBroadcaster(self); L = []
                for v in C.VIEWS:
                    t = TransformStamped(); t.header.frame_id, t.child_frame_id = "robot1/base", "robot1/cam_" + v.name; p, q = t.transform.translation, t.transform.rotation; p.x, p.y, p.z = v.at; R = v.R; w = math.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
                    if w > .05: q.w, q.x, q.y, q.z = w, (R[2, 1] - R[1, 2]) / 4 / w, (R[0, 2] - R[2, 0]) / 4 / w, (R[1, 0] - R[0, 1]) / 4 / w
                    else: e, V = np.linalg.eigh((R + R.T) / 2); ax = V[:, 2]; q.x, q.y, q.z = map(float, ax); q.w = 0.0
                    L.append(t)
                self.stb.sendTransform(L)
            for c in ([C.FISH] if KIND[0] == "C" else self.order):
                self.create_subscription(Image, f"/robot1/cam_{c.name}/image_raw", lambda m, c=c: self.put(c.name, "rgb", m), Q, callback_group=g); self.lidar or self.create_subscription(Image, f"/robot1/cam_{c.name}/depth", lambda m, c=c: self.put(c.name, "z", m), Q, callback_group=g)
            self.create_timer(.05, self.next, callback_group=MutuallyExclusiveCallbackGroup())

        def on_tf(self, m):
            for t in m.transforms:
                if t.child_frame_id == "robot1/FrontCamera": R = self._quat_to_rot(*(getattr(t.transform.rotation, k) for k in "xyzw")); self.pan = math.degrees(math.atan2(R[1, 2], R[0, 2]))

        def put(self, name, k, m):
            with self.lk: self.slot.setdefault(name, {})[k] = m

        def next(self):
            """차례인 카메라의 새 그림이 있으면 1장 추론. 없으면 다음 카메라로 넘어간다"""
            now = self._now_sec()
            if now - self._last_infer_sim < self._min_period_s: return
            for j in range(len(self.order)):
                i = (self.turnno + j) % len(self.order); c = self.order[i]; src = "fish" if KIND[0] == "C" else c.name
                with self.lk: s = dict(self.slot.get(src, {}))
                m = s.get("rgb"); z = s.get("z"); st = m and m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                if m is None or getattr(c, "done", -1) >= st or (not self.lidar and (z is None or z.header.stamp != m.header.stamp)) or (self.lidar and self.scan is None): continue
                c.done = st; self.turnno = i + 1; self.cam = c
                if KIND == "C2":
                    w = cv2.remap(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), *self.maps[i], cv2.INTER_LINEAR); o = Image(); o.header.stamp = m.header.stamp; o.width, o.height, o.encoding, o.step = c.w, c.h, "rgb8", 3 * c.w; o.data = w.tobytes(); m = o
                d = lidar_depth(c, np.asarray(self.scan.ranges, np.float32), self.scan.angle_min, self.scan.angle_increment) if self.lidar else np.frombuffer(z.data, np.float32).reshape(z.height, z.width)
                with self._lock: self._cam_info = (c.f, c.f, c.cx, c.cy, "robot1/cam_" + c.name); self._latest_depth = d
                self.run(m); return

        def run(self, m): self.t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; hook[0] = self.box; super()._on_rgb(m)

        def _on_rgb(self, m):
            if not self.many: self.cam = self.order[0]; self.run(m)

        def box(self, r):
            c = self.cam; self.f.write(f"{self.t:.2f},{c.name},frame,,,,,,{self.pan:.1f},\n")
            for b, q in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist()):
                if self.many and self.lidar: floor_cap(c, self._latest_depth, b)          # 바로 뒤에 원본이 이 그림으로 거리를 잰다
                y = (b[1] + b[3]) / 2; d = c.rays([b[0], b[2]] if not c.fish else [(b[0] + b[2]) / 2] * 2, [y, y]); e = np.degrees(np.arctan2(d[:, 1], d[:, 0])) + self.pan; self.f.write(f"{self.t:.2f},{c.name},box,{q:.2f}," + ",".join(f"{v:.0f}" for v in b) + f",{e[0]:.1f},{e[1]:.1f}\n")

        def _register_person(self, x, y, conf):
            o = super()._register_person(x, y, conf); self.f.write(f"{self.t:.2f},{self.cam.name},at,{conf:.2f},{x:.2f},{y:.2f},{o[0]},{int(o[1])},,\n"); return o
    hook = [None]; p0 = yolo.predict

    def p1(self, *a, **q):
        r = p0(self, *a, **q); hook[0] and hook[0](r[0]); return r
    yolo.predict = p1; return Multi
