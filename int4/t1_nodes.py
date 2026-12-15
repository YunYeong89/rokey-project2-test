#!/usr/bin/env python3
"""test1 노드를 원본 그대로 불러와 로봇 이름 · 일시정지만 덧붙여 실행한다 (원본 파일은 고치지 않는다).

    t1_nodes.py mapper|planner|controller|people [원본 인자...] --ros-args -r ...      (mapper --slam-on: run.py --slam on 용)
덧붙인 것
  - 저장 위치: 원본은 저장소의 ares_maps/ 를 덮어쓴다 → INT4_OUT/ares_maps (팀 지도 파일을 지키려고)
  - planner, controller: /robot1/explore_enable (Bool) 이 false 면 쉰다. 쉬는 동안 '막힘' · '시간 초과' 시계도 멈춘다
  - planner: 탐색 범위 INT4_BOUNDS (x최소,x최대,y최소,y최대). test1 장면은 먼 벽을 지워 건물 밖으로 나갈 수 있어 남쪽 -5.5 → -2.2, 서쪽 -17.5 → -11.5 (벽 안쪽) 로 좁혔다
  - planner: 지도가 다 차면 카메라가 아직 못 본 곳을 골라 순찰하고, 다 보면 /planner/explore_done 을 낸다
"""
import array, json, os, sys, time
import cv2
from pathlib import Path

HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / "isaacpjt" / "scripts"))
kind = sys.argv.pop(1); ONE = "--one-side" in sys.argv; ONE and sys.argv.remove("--one-side"); LOOK = "--look-side" in sys.argv; LOOK and sys.argv.remove("--look-side"); HALF = 40.0; ARC = "--arc-turn" in sys.argv; ARC and sys.argv.remove("--arc-turn")
if "--cam-half" in sys.argv: _k = sys.argv.index("--cam-half"); HALF = float(sys.argv[_k + 1]); del sys.argv[_k:_k + 2]          # 앞 카메라가 본 곳을 칠할 때 쓰는 반쪽 시야각
SLAM_ON = "--slam-on" in sys.argv; SLAM_ON and sys.argv.remove("--slam-on"); OUT = Path(os.path.expanduser(os.environ.get("INT4_OUT", "~/ares_logs/int4"))); OUT.mkdir(parents=True, exist_ok=True)
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import Bool, Float32MultiArray, String  # noqa: E402
sys.path.insert(0, str(HERE)); from clean_map import clean  # noqa: E402
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Pausable:
    """/robot1/explore_enable 을 받아 enabled 를 바꾼다 (처음에는 쉼)"""
    def _gate(self):
        self.enabled = False; self.create_subscription(Bool, "/robot1/explore_enable", self._on_enable, LATCH)

    def _on_enable(self, m):
        if m.data != self.enabled: self.enabled = m.data; self.on_gate(m.data); self.get_logger().info("탐색 " + ("재개" if m.data else "멈춤"))

    def on_gate(self, on): pass


if kind == "mapper":
    import lightweight_depth_mapper as M

    class Mapper(M.LightweightFusion2DMapper):
        """원본은 센서 시각의 위치가 아직 안 왔으면 최신 위치를 대신 쓴다 → 돌 때 0.02초만 어긋나도 비스듬한 가짜 벽이 생기고, 깊이 층은 지워지지 않아 통로가 막힌다.
        그 시각의 위치가 올 때까지 잠깐 (0.3초까지) 기다리고, 그래도 없으면 그 프레임을 버린다"""
        n_ok = n_wait = n_drop = 0

        def _lookup_tf_at(self, target, source, stamp):
            t = M.Time.from_msg(stamp); t0 = time.time(); first = True
            while time.time() - t0 < 0.3:
                try:
                    r = self._tf_buffer.lookup_transform(target, source, t); self.n_ok += 1; self.n_wait += not first; return r
                except M.TransformException: first = False; time.sleep(0.004)
            self.n_drop += 1
            if self.n_drop % 50 == 1: self.get_logger().warn(f"그 시각의 위치가 안 와서 버린 프레임 {self.n_drop} (기다려서 쓴 것 {self.n_wait}, 쓴 것 {self.n_ok})")
            return None
    if SLAM_ON:
        from nav_msgs.msg import Odometry

        class _NoTF:            # map → robot1/odom 은 slam_toolbox 만 낸다
            def __init__(self, *a): pass
            def sendTransform(self, *a): pass
        M.StaticTransformBroadcaster = _NoTF

        class SlamMapper(Mapper):
            """--slam on: 벽과 빈칸은 slam_toolbox 의 /map 을 쓰고, 이 노드는 SLAM 위치 기준으로 깊이 장애물 (낮은 잔해 · 탁자) 만 쌓는다.
            내는 것  /map_obstacles (깊이 장애물만: 100 높은 것, 65 낮은 잔해, 0 바닥, -1 못 봄),  /map_fused (SLAM 지도 + 깊이 장애물. 탐색기 · Nav2 · 웹이 쓴다),  /slam/map (SLAM 지도 그대로, 웹의 'SLAM 지도' 단추용)
            지도를 합치는 일을 따로 노드로 빼지 않은 이유: 깊이 층이 이 노드 안에 있어 여기서 합치는 편이 간단하고 지연이 없다"""
            def __init__(self, *a, **k):
                super().__init__(*a, **k); self.destroy_publisher(self._map_pub); self._map_pub = self.create_publisher(M.OccupancyGrid, "/map_fused", LATCH); self._obs_pub = self.create_publisher(M.OccupancyGrid, "/map_obstacles", LATCH); self._slam_pub = self.create_publisher(M.OccupancyGrid, "/slam/map", LATCH)
                self.was2 = M.np.zeros((self._h, self._w), bool); self.create_subscription(Odometry, "/robot2/odom", self.on_odom2, M.qos_profile_sensor_data, callback_group=self._pub_cb_group)
                self.slam = None; self.create_subscription(M.OccupancyGrid, "/map", self.on_slam, LATCH, callback_group=self._pub_cb_group)

            def on_odom2(self, m):
                """robot2 가 밟은 자리는 빈칸. 라이다 점에서 robot2 를 지우므로 그 자리가 '모름' 으로 남아 기지가 '몸이 안 들어가는 틈' 이 된다 (map → robot2/odom 은 고정, 0)"""
                p = m.pose.pose.position; j, i = int((p.x - self._x_min) * self._inv_res), int((p.y - self._y_min) * self._inv_res); r = int(0.6 * self._inv_res)
                if not (r < i < self._h - r and r < j < self._w - r) or self.was2[i, j] and self.was2[i - r // 2, j] and self.was2[i + r // 2, j] and self.was2[i, j - r // 2] and self.was2[i, j + r // 2]: return
                self.was2[i - r:i + r + 1, j - r:j + r + 1] = True

            def on_slam(self, m):
                np = M.np; i = m.info; g = np.asarray(m.data, np.int8).reshape(i.height, i.width); out = np.full((self._h, self._w), -1, np.int8); r = self._res
                c = ((self._x_min + (np.arange(self._w) + .5) * r - i.origin.position.x) / i.resolution).astype(int); v = ((self._y_min + (np.arange(self._h) + .5) * r - i.origin.position.y) / i.resolution).astype(int)
                cx, vy = np.flatnonzero((self._x_min + (np.arange(self._w) + .5) * r >= i.origin.position.x) & (c < i.width)), np.flatnonzero((self._y_min + (np.arange(self._h) + .5) * r >= i.origin.position.y) & (v < i.height))
                out[np.ix_(vy, cx)] = g[np.ix_(v[vy], c[cx])]
                with self._lock: self.slam = out; self._dirty = True
                self._slam_pub.publish(m)

            def _lookup_tf_at(self, target, source, stamp):
                """센서 시각의 odom → 센서 (정확히) 에 지금의 map → odom 을 곱한다. map → odom 은 천천히 바뀌고 SLAM 이 늦게 내므로 그 시각을 기다리지 않는다"""
                if super()._lookup_tf_at(target, source, stamp) is None: return None
                try: return self._tf_buffer.lookup_transform_full(self._map_frame, M.Time(), source, M.Time.from_msg(stamp), target)
                except M.TransformException: return None

            def _on_scan(self, msg): pass           # 벽은 SLAM 이 맡는다

            def _build_occupancy_array(self):
                np = M.np; tall = self._depth_seen & (self._depth_tall_lo >= 1.15); low = self._depth_seen & (self._depth_lo >= 1.15) & ~tall; floor = self._depth_seen & (self._depth_lo <= -0.25) & ~tall & ~low
                o = np.full((self._h, self._w), -1, np.int8); o[floor] = 0; o[low] = 65; o[tall] = 100; self.obs = o
                if self.slam is None: return o, 0, int((tall | low).sum())
                g = self.slam.copy(); g[(g < 0) & (floor | self.was2)] = 0; g[low & (g < 90)] = 65; g[tall] = 100; return g, int((self.slam >= 90).sum()), int((tall | low).sum())

            def _publish_map(self):
                if self.slam is None: return            # SLAM 지도가 오기 전에는 내지 않는다
                super()._publish_map(); o = getattr(self, "obs", None)
                if o is not None and self._now_sec() - getattr(self, "obs_t", 0) > 1.0:
                    self.obs_t = self._now_sec(); m = M.OccupancyGrid(); m.header.frame_id = self._map_frame; m.header.stamp = self.get_clock().now().to_msg(); i = m.info; i.resolution, i.width, i.height = self._res, self._w, self._h; i.origin.position.x, i.origin.position.y, i.origin.orientation.w = self._x_min, self._y_min, 1.0; m.data = array.array("b", o.tobytes()); self._obs_pub.publish(m)
        Mapper = SlamMapper
    M.LightweightFusion2DMapper = Mapper
elif kind == "people":
    import go2_hospital_person_mapper as M
    if "--imgsz" in sys.argv:           # 원본은 imgsz=416 으로 고정되어 있다
        k = sys.argv.index("--imgsz"); SZ = int(sys.argv[k + 1]); del sys.argv[k:k + 2]
        import ultralytics; _pred = ultralytics.YOLO.predict; ultralytics.YOLO.predict = lambda self, *a, **q: _pred(self, *a, **{**q, "imgsz": SZ})
    class Person(M.HospitalPersonMapper):
        """원본 그대로 + YOLO 가 잡은 것을 모두 yolo.csv 에 남긴다 (지나침 지표용). frame = 본 화면, box = 박스, at = 깊이로 구한 지도 위치"""
        f = None; saved = -9.0

        def _on_rgb(self, msg):
            global _log
            self.t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.f is None: self.f = open(OUT / "yolo.csv", "w", buffering=1); self.f.write("t,kind,conf,a,b,c,d\n")
            _log = self._box; self.bx = []; self.at = []; self.tfc = None; D = self._latest_depth; super()._on_rgb(msg)
            if os.environ.get("INT4_DEPTH_LOG") == "1" and self.bx and D is not None and self.tfc and self.t - self.saved > 0.5:          # 박스가 있을 때 0.5초마다 화면 · 깊이 · 카메라 자세 (tools/depth_fix.py 가 쓴다)
                np = M.np; self.saved = self.t; (OUT / "depth").mkdir(exist_ok=True); w = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3); w = w[..., ::-1] if msg.encoding == "rgb8" else w; q = self.tfc.transform
                np.savez_compressed(OUT / "depth" / f"{self.t:08.2f}.npz", depth=np.asarray(D, np.float16), rgb=M.cv2.imencode(".jpg", w)[1], box=np.array(self.bx), at=np.array(self.at), k=np.array(self._cam_info[:4], float), tf=np.array([q.translation.x, q.translation.y, q.translation.z, q.rotation.x, q.rotation.y, q.rotation.z, q.rotation.w]))

        def _lookup_tf_at(self, *a, **k):
            o = super()._lookup_tf_at(*a, **k); self.tfc = o; return o

        def _box(self, r):
            self.f.write(f"{self.t:.2f},frame,,,,,\n")
            for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist()): self.bx.append([*b, c]); self.f.write(f"{self.t:.2f},box,{c:.2f}," + ",".join(f"{v:.0f}" for v in b) + "\n")

        def _register_person(self, px, py, conf):
            o = super()._register_person(px, py, conf); self.at.append([px, py, conf]); self.f.write(f"{self.t:.2f},at,{conf:.2f},{px:.2f},{py:.2f},{o[0]},{int(o[1])}\n"); return o
    _log = None; import ultralytics as _U; _p0 = _U.YOLO.predict

    def _p1(self, *a, **q):
        r = _p0(self, *a, **q); _log and _log(r[0]); return r
    _U.YOLO.predict = _p1; M.HospitalPersonMapper = Person
elif kind == "planner":
    import go2_global_planner as M

    _astar = M.astar_2d; M.astar_2d = lambda b, c, s, g, max_expansions=400000: _astar(b, c, s, g, max_expansions)      # 원본 한도 6만 칸은 30 m 넘게 돌아가는 길에서 모자라 '길 없음' 이 된다

    class Planner(Pausable, M.Go2GlobalPlanner):
        def __init__(self, *a, **k):
            b = list(map(float, os.environ.get("INT4_BOUNDS", "-11.5,9.0,-2.2,9.5").split(","))); k.update(explore_x_bounds=tuple(b[:2]), explore_y_bounds=tuple(b[2:]))
            super().__init__(*a, **k); self._gate(); self.side = None; self.lap = 0; self.prev = None; self.eye = None; self.tried = []; self.said = False; self.again = False; self.big = 0.0; self.shut_t = None; self.cleaned = None; self.ppl = []; self.again_seen = {}; self.create_subscription(String, "/detected_people", lambda m: setattr(self, "ppl", json.loads(m.data)), LATCH); self.done = self.create_publisher(Bool, "/planner/explore_done", LATCH)
            self.sidep = self.create_publisher(Float32MultiArray, "/robot1/look_side", 2)
            if LOOK: self.create_timer(0.2, self._side, callback_group=self._plan_cb_group)
            self.lookp = self.create_publisher(Float32MultiArray, "/robot1/look_person", 2); self.first = {}; self.ck = None
            if os.environ.get("INT4_CHECK_NOW") == "1": self.create_timer(0.2, self._check_now, callback_group=self._plan_cb_group)

        def on_gate(self, on):
            if on:          # 다시 시작: 지금 자리에서 새로 고른다 (쉬는 동안 시간 초과로 목표가 버려지지 않게)
                with self._lock: self._pending_request = None
                self._target = None; self._dead_end_check_until_sim = 0.0

        def _check_now(self):
            """INT4_CHECK_NOW=1: 사람 같은 것이 0.8초가 지나도 1 ~ 3번만 보였으면 그 자리에 서서 그쪽을 본다 (한 사람에 한 번, 최대 3초. 멈추고 도는 것은 mission_bridge). 본 것은 '다시 보러' 두 번 중 한 번으로 친다"""
            m, p = self._map_msg, self._get_robot_pose()
            if not self.enabled or m is None or p is None: self.ck = None; return
            np = M.np; x, y, a = p; now = self._now_sec(); wrap = lambda v: M.math.atan2(M.math.sin(v), M.math.cos(v))  # noqa: E731
            if self.ck:
                i_, t0, k, b_ = self.ck
                if abs(wrap(k - a)) < 0.3: self.again_seen.setdefault(i_, []).append(b_); self.ck = None
                elif now - t0 > 3.0: self.ck = None
                return
            b, c = self._x_bounds, self._y_bounds; i = m.info; g = np.asarray(m.data, np.int8).reshape(i.height, i.width)
            for q in self.ppl:
                n, X, Y = q["id"], q["map_x"], q["map_y"]; t0 = self.first.setdefault(n, now); d = M.math.hypot(X - x, Y - y); k = M.math.atan2(Y - y, X - x)
                if t0 < 0 or q["hits"] >= 4 or now - t0 < 0.8 or not 0.8 < d < 5.0 or abs(wrap(k - a)) > 2.2 or not (b[0] - 0.4 < X < b[1] + 0.8 and c[0] - 0.3 < Y < c[1] + 0.8): continue
                if any(o["hits"] >= 4 and M.math.hypot(o["map_x"] - X, o["map_y"] - Y) < 1.0 for o in self.ppl): continue          # 이미 찾은 사람
                r = np.arange(0.3, max(0.35, d - 0.5), 0.05); u, v = ((x + r * np.cos(k) - i.origin.position.x) / i.resolution).astype(int).clip(0, i.width - 1), ((y + r * np.sin(k) - i.origin.position.y) / i.resolution).astype(int).clip(0, i.height - 1)
                if (g[v, u] >= 90).any(): continue          # 벽에 가림: 나중에 다시 보러 간다
                self.first[n] = -1.0; self.ck = (n, now, k, M.math.atan2(y - Y, x - X)); f = Float32MultiArray(); f.data = [float(k)]; self.lookp.publish(f)
                self.get_logger().info(f"[CHECK] 사람 같은 것 {n} ({X:.1f}, {Y:.1f}) 을 {q['hits']}번만 봄 → 그 자리에서 확인 ({d:.1f} m, {np.degrees(wrap(k - a)):+.0f}도)"); return

        def _side(self):
            """--side turn: 3 m 안에서 벽에 안 가리고 보이는데 앞 카메라가 아직 못 본 바닥이 옆 (45 ~ 135도) 에 넓게 있으면 (문, 갈림길, 가구 사이) 그 방향을 낸다 → mission_bridge 가 멈춰서 몸을 돌린다"""
            m, p = self._map_msg, self._get_robot_pose()
            if not self.enabled or m is None or p is None: return
            self._look(); np = M.np; i = m.info; g = np.asarray(m.data, np.int8).reshape(i.height, i.width); x, y, a = p; now = self._now_sec()
            if self.side and (now - self.side[0] < 6 or M.math.hypot(x - self.side[1], y - self.side[2]) < 1.2): return
            D = np.deg2rad(np.arange(45, 136, 3)); r = np.arange(0.4, 3.01, 0.1)[:, None]; out = []; b, c = self._x_bounds, self._y_bounds
            for s in (1, -1):
                th = a + s * D; X, Y = x + r * np.cos(th), y + r * np.sin(th); u, v = ((X - i.origin.position.x) / i.resolution).astype(int).clip(0, i.width - 1), ((Y - i.origin.position.y) / i.resolution).astype(int).clip(0, i.height - 1)
                see = (np.cumsum(g[v, u] >= 90, axis=0) == 0) & (g[v, u] == 0) & ~self.eye[v, u] & (X > b[0]) & (X < b[1]) & (Y > c[0]) & (Y < c[1]); w = see * r * 0.1 * 0.0524; area = float(w.sum())
                if area > 1.2: k = float((w * D).sum() / area); out.append((area, s * min(k, 1.4)))
            if not out: return
            out.sort(reverse=True); self.side = (now, x, y); q = Float32MultiArray(); q.data = [float(a + k) for _, k in out]; self.sidep.publish(q); self.get_logger().info(f"[SIDE] ({x:.1f}, {y:.1f}) 옆에 못 본 곳 " + ", ".join(f"{np.degrees(k):+.0f}도 {s:.1f} m2" for s, k in out))

        def _plan_tick(self):
            if not self.enabled: return
            self._look(); super()._plan_tick()
            if self._in_patrol_mode and self._target not in (None, self.prev):      # 순찰 지점 하나를 고를 때마다 목록을 새로 (방금 본 곳은 빠지게)
                self.prev = self._target; self.lap += 1; self._patrol_waypoints = [self._target]; self._patrol_idx = 0
            elif self._in_patrol_mode and self._target is None and self._patrol_waypoints: self.tried += self._patrol_waypoints; self._patrol_waypoints = []

        def _build_cropped_cost_layers(self, m, rx, ry, now_sim):
            """탐색 범위 밖으로는 길도 내지 않는다 (원본은 목표만 범위 안에서 고르고 길은 밖으로도 낸다: test1 장면은 먼 벽을 지워 서쪽 문 · 북쪽으로 나가 x -20 까지 갔다).
            로봇이 이미 밖에 있으면 (밀려남) 돌아올 수 있게, 지금 자리보다 더 먼 쪽만 막는다"""
            if m is not self.cleaned: self.cleaned = clean(m)
            L = super()._build_cropped_cost_layers(m, rx, ry, now_sim)
            if L is not None:
                B, ox, oy, res = L[1], L[4], L[5], L[6]; h, w = B.shape; e = 0.4; xb, yb = self._x_bounds, self._y_bounds
                x0, x1, y0, y1 = min(xb[0] - e, rx - 0.3), max(xb[1] + e, rx + 0.3), min(yb[0] - e, ry - 0.3), max(yb[1] + e, ry + 0.3)
                c = lambda v, o, n: min(n, max(0, int((v - o) / res)))  # noqa: E731
                B[:c(y0, oy, h)] = True; B[c(y1, oy, h):] = True; B[:, :c(x0, ox, w)] = True; B[:, c(x1, ox, w):] = True
            return L

        # --- 카메라가 본 곳 기억: 라이다 지도는 금방 다 차지만 사람은 앞 카메라 (87도) 로 본 곳에서만 찾을 수 있다
        def _look(self):
            m, p = self._map_msg, self._get_robot_pose()
            if m is None or p is None: return
            i = m.info; g = M.np.asarray(m.data, M.np.int8).reshape(i.height, i.width)
            if self.eye is None: self.eye = M.np.zeros(g.shape, bool)
            x, y, a = p; th = a + M.np.deg2rad(M.np.linspace(-HALF, HALF, int(2 * HALF) + 1)); r = M.np.arange(0.3, 4.5, 0.05)[:, None]
            gx = ((x + r * M.np.cos(th) - i.origin.position.x) / i.resolution).astype(int).clip(0, i.width - 1); gy = ((y + r * M.np.sin(th) - i.origin.position.y) / i.resolution).astype(int).clip(0, i.height - 1)
            open_ = M.np.cumsum(g[gy, gx] >= 90, axis=0) == 0; self.eye[gy[open_], gx[open_]] = True

        def _extract_patrol_points(self, grid, blocked, ox, oy, res):
            """안 본 빈칸이 많이 남은 곳을 실제 길이 가까운 순으로. 없으면 탐색 끝."""
            np = M.np; i = self._map_msg.info; x0, y0 = round((ox - i.origin.position.x) / res), round((oy - i.origin.position.y) / res); h, w = grid.shape; rx, ry, _ = self._get_robot_pose()
            eye = self.eye[y0:y0 + h, x0:x0 + w]; yy, xx = np.mgrid[:h, :w]; X, Y = ox + (xx + .5) * res, oy + (yy + .5) * res; b, c = self._x_bounds, self._y_bounds
            inside = (X > b[0]) & (X < b[1]) & (Y > c[0]) & (Y < c[1]); safe = (grid == 0) & ~blocked; reach = np.zeros_like(safe); far = np.full(safe.shape, 1e9, np.float32); q = M.deque(); s = (int((ry - oy) / res), int((rx - ox) / res)); near = np.argwhere(safe[max(0, s[0]-12):s[0]+13, max(0, s[1]-12):s[1]+13])
            for v in near[:400]: v = (v[0] + max(0, s[0]-12), v[1] + max(0, s[1]-12)); reach[v] = True; far[v] = 0; q.append(v)
            while q:
                u, v = q.popleft()
                for d, e in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    n, o = u + d, v + e
                    if 0 <= n < h and 0 <= o < w and safe[n, o] and not reach[n, o]: reach[n, o] = True; far[n, o] = far[u, v] + res; q.append((n, o))
            reach &= inside
            for p in self.ppl:          # 두세 번만 본 사람은 안 본 곳보다 먼저 다시 보러 간다: 2.3 m 쯤 떨어져, 걸어가는 쪽에 사람이 있고 벽에 안 가리는 자리로 (사람마다 두 번까지. 기록에서 YOLO 가 가장 잘 찾은 거리가 2 ~ 3 m). 전에는 그 둘레를 '안 본 곳' 으로 되돌리기만 해서, 멀리서 스쳐 보면 다시 본 것이 되어 빠졌다
                V = self.again_seen.setdefault(p["id"], []); k_ = len(V); a, b_ = p["map_x"], p["map_y"]
                if p["hits"] >= 4 or k_ >= 2 or not (b[0] - 0.4 < a < b[1] + 0.8 and c[0] - 0.3 < b_ < c[1] + 0.8): continue
                d = np.hypot(X - a, Y - b_); other = np.ones(d.shape, bool) if not V else np.cos(np.arctan2(Y - b_, X - a) - V[0]) < 0.26      # 두 번째는 다른 쪽 (75도 넘게) 에서: 휠체어 같은 것에 가려 있었을 수 있다
                go = np.hypot(X - rx, Y - ry); face = ((X - rx) * (a - X) + (Y - ry) * (b_ - Y)) / np.maximum(go * d, 1e-3)      # 1 = 가는 방향 그대로 사람이 보인다
                d = np.where(reach & other & (d > 1.5) & (d < 3.2) & (go >= 1.5), np.abs(d - 2.3) + 1.0 - face, 99.0)
                for _ in range(60):
                    n, o = np.unravel_index(d.argmin(), d.shape)
                    if d[n, o] > 90: break
                    L = np.linspace(0, 1, 60)[:-12]; v, u = ((Y[n, o] + (b_ - Y[n, o]) * L - oy) / res).astype(int).clip(0, h - 1), ((X[n, o] + (a - X[n, o]) * L - ox) / res).astype(int).clip(0, w - 1)
                    if not (grid[v, u] >= 90).any(): V.append(float(np.arctan2(Y[n, o] - b_, X[n, o] - a))); self.get_logger().info(f"사람 같은 것 ({a:.1f}, {b_:.1f}) 을 {p['hits']}번만 봄 → 먼저 다시 보러 ({X[n, o]:.1f}, {Y[n, o]:.1f}), {k_ + 1}번째"); return [(float(X[n, o]), float(Y[n, o]))]
                    d[np.hypot(X - X[n, o], Y - Y[n, o]) < 0.3] = 99.0
            left = reach & ~eye; out = []; k = int(2.0 / res)
            for _ in range(30):
                if left.sum() * res * res < 1.0: break
                d = np.where(left, far, 1e9); n, o = np.unravel_index(d.argmin(), d.shape); px, py = X[n, o], Y[n, o]; area = left[max(0, n-k):n+k, max(0, o-k):o+k].sum() * res * res
                left[np.hypot(X - px, Y - py) < 1.5] = False
                if area < 1.0 or any(M.math.hypot(px - a, py - b_) < 1.5 for a, b_ in self.tried): continue
                # 안 본 덩어리의 가운데를 목표로 (가장자리까지 가면 안쪽을 보게)
                zone = reach & ~eye & (np.hypot(X - px, Y - py) < 2.0); m_ = np.hypot(X - X[zone].mean(), Y - Y[zone].mean()); m_[~zone] = 1e9; n, o = np.unravel_index(m_.argmin(), m_.shape); t = (float(X[n, o]), float(Y[n, o]))
                if any(M.math.hypot(t[0] - a, t[1] - b_) < 0.3 for a, b_ in self.tried): continue          # 이미 해 본 자리 (시작점만 다르고 가운데가 같은 덩어리). 안 거르면 길이 없는 지점을 끝없이 다시 고른다
                (out.append(t) if M.math.hypot(t[0] - rx, t[1] - ry) >= 1.5 else None)      # 원본은 1.5 m 안의 지점을 건너뛴다
            rest = (reach & ~eye).sum() * res * res; self.get_logger().info(f"카메라로 안 본 곳 {rest:.1f} / {reach.sum() * res * res:.0f} m2, 갈 곳 {len(out)}")
            if not out and self.tried and not self.again and rest > 5: self.again = True; self.tried = []; self.get_logger().info("못 간 곳을 한 번 더"); return self._extract_patrol_points(grid, blocked, ox, oy, res)
            area = float(reach.sum() * res * res); self.big = max(self.big, area)
            now = self._now_sec(); shut = area < 0.6 * self.big
            if not shut: self.shut_t = None
            elif self.shut_t is None: self.shut_t = now
            if not out and not self.said and shut and now - self.shut_t < 30: return super()._extract_patrol_points(grid, blocked, ox, oy, res)      # 갈 수 있는 곳이 갑자기 줄었다 = 문이 잠깐 막힘 (상대 로봇 · 잡음). 30초까지 기다린다 (전에는 횟수로 세어 5분 넘게 같은 두 지점을 오갔다)
            if not out and not self.said and (area > 30 or shut): self.said = True; self.get_logger().info(f"탐색 끝: 카메라로 안 본 곳 {rest:.1f} m2 남음 " + ("(길이 막혀 갇힘)" if shut else "(작은 구석 · 길을 못 찾은 곳)")); self.done.publish(Bool(data=True))
            return out or super()._extract_patrol_points(grid, blocked, ox, oy, res)
    M.Go2GlobalPlanner = Planner
    if ONE:
        import wall_follow as WF

        SEEN, JUMP = float(os.environ.get("INT4_WALL_SEEN", "0.8")), float(os.environ.get("INT4_WALL_JUMP", "12"))          # 둘레를 이만큼 봤으면 들르지 않는다 / 벽을 따라 이만큼 앞까지 볼 곳이 없으면 이 벽은 끝

        class OneSide(Planner):
            """--wall-mode one_side: --wall-side 쪽 벽만 따라 돈다 (wall_follow.py). 목표는 닿거나 막힐 때까지 바꾸지 않는다. 벽을 다 돌면 남은 frontier · 안 본 곳으로 (원래 방식)"""
            def __init__(self, *a, **k):
                super().__init__(*a, **k); self.phase = "wall"; self.goal = None; self.anchor = None; self.done_at = []; self.trail_ = []; self.skips = 0; self.band = None; self.peeked = []; self.peek = None; self.since = 0.0

            def on_gate(self, on):
                super().on_gate(on); self.goal = None; self.since = 0.0

            def _build_cropped_cost_layers(self, m, rx, ry, now):
                """벽 띠 (비용 0) 를 지금 따라가는 벽에만 준다. 반대쪽 벽 옆은 보통 비용"""
                L = super()._build_cropped_cost_layers(m, rx, ry, now)
                if L is not None:
                    np = M.np; c = L[2]; c[c == 0.0] = 0.40
                    if self.band is not None and self.phase == "wall":
                        b, bx, by = self.band; r = L[6]; j, i = int(round((L[4] - bx) / r)), int(round((L[5] - by) / r)); h, w = c.shape; y0, y1, x0, x1 = max(0, -i), min(h, b.shape[0] - i), max(0, -j), min(w, b.shape[1] - j)
                        if y0 < y1 and x0 < x1: q = np.zeros(c.shape, bool); q[y0:y1, x0:x1] = b[y0 + i:y1 + i, x0 + j:x1 + j]; c[q & (c == 0.40)] = 0.0
                return L

            def _seen(self, x, y, r=1.5):
                """그 둘레 빈칸을 카메라가 본 비율"""
                np = M.np; i = self._map_msg.info; g = np.asarray(self._map_msg.data, np.int8).reshape(i.height, i.width); a, b = int((y - i.origin.position.y) / i.resolution), int((x - i.origin.position.x) / i.resolution); k = int(r / i.resolution); s = np.s_[max(0, a - k):a + k + 1, max(0, b - k):b + k + 1]; f = (g[s] >= 0) & (g[s] < 90); return float((f & self.eye[s]).sum() / max(1, f.sum()))

            def _plan_tick(self):
                if not self.enabled: return
                if self.phase == "wall" and self._wall_tick(): return
                super()._plan_tick()

            def _wall_tick(self):
                m, p = self._map_msg, self._get_robot_pose(); now = self._now_sec()
                if m is None or p is None or now <= 0: return False
                self._look(); rx, ry, yaw = p; self._record_visited(rx, ry)
                if self._start_sim is None: self._start_sim = now
                with self._lock: req, self._pending_request = self._pending_request, None
                L = self._build_cropped_cost_layers(m, rx, ry, now)
                if L is None: return False
                grid, blocked, soft, _near, ox, oy, res = L; np = M.np
                if self.goal:
                    d = M.math.hypot(self.goal[0] - rx, self.goal[1] - ry)
                    if d < (0.6 if self.peek else 1.0):
                        if self.peek:          # 문 안: 좌우를 둘러보고 나온다
                            q = Float32MultiArray(); q.data = [float(yaw + 1.0), float(yaw - 1.0)]; self.sidep.publish(q); self.get_logger().info(f"[WALL] 문 안 ({rx:.1f}, {ry:.1f}) 둘러보기"); self.peek = None
                        self.trail_.append(self.goal); self.goal = None; self.skips = 0
                    elif req == "blacklist" or now - self.since > 25: self.get_logger().info(f"[WALL] ({self.goal[0]:.1f}, {self.goal[1]:.1f}) 에 못 감 → 벽을 따라 더 앞으로"); self.skips += 1; self.goal = None; self.peek = None
                if self.goal is None and not self._next(grid, ox, oy, res, rx, ry, yaw, now): return False
                path = self._plan_to(blocked, soft, ox, oy, res, rx, ry, *self.goal)
                if path is None: self.skips += 1; self.goal = None; self.peek = None; return True
                self._target = self.goal; self._path_world = path; self._target_assigned_sim = self.since; self._last_replan_sim = now; self._publish_path(); self._publish_state("ACTIVE"); self._publish_markers(rx, ry, f"WALL {self._wall_side}"); return True

            def _next(self, grid, ox, oy, res, rx, ry, yaw, now):
                W = WF.Walls(grid, ox, oy, res, (*self._x_bounds, *self._y_bounds), (rx, ry), 1 if self._wall_side == "left" else -1); h = M.math.hypot
                for r in W.rooms:          # 지나는 길의 문: 아직 안 들여다봤고 카메라로도 안 본 방
                    if h(r["door"][0] - rx, r["door"][1] - ry) < 2.0 and all(h(r["door"][0] - a, r["door"][1] - b) > 1.0 for a, b in self.peeked) and self._seen(*r["peek"], 1.2) < 0.8:
                        self.peeked.append(r["door"]); self.goal = self.peek = r["peek"]; self.since = now; self.get_logger().info(f"[WALL] 문 ({r['door'][0]:.1f}, {r['door'][1]:.1f}) 안을 들여다봄, 안쪽 {r['area']:.0f} m2"); return True
                n = W.nearest(self.anchor, None) if self.anchor else W.nearest((rx, ry), yaw, 1 if self._wall_side == "left" else -1)
                if n is None or self.skips > 8: return self._finish("따라갈 벽이 없음")
                k, i = n; q, s = W.loops[k]; far = 3.0 + 2.0 * self.skips; tot = s[-1]
                while far < min(tot, 3.0 + 2.0 * self.skips + JUMP):
                    g = W.ahead(k, i, far); wall = W.d[W.ij(g)] < 1.3
                    if (wall and self._seen(*g) < SEEN or W.open_at(g)) and h(g[0] - rx, g[1] - ry) > 1.2 and all(h(g[0] - a, g[1] - b) > 1.0 for a, b in self.trail_): break          # 벽이 없는 구간 (탐색 범위의 끝), 카메라로 이미 다 본 구간, 이미 들른 자리는 건너뛴다
                    far += 1.0
                else:
                    self.done_at.append(q[::10]); rest = [(e, j) for j, (c, t) in enumerate(W.loops) if t[-1] >= 12 and j != k and not any(np_min(c, o) < 0.5 for o in self.done_at) for e in [np_min(c, M.np.array([[rx, ry]]))]]
                    if not rest: return self._finish("벽을 한 바퀴 다 봄")
                    c = W.loops[min(rest)[1]][0]; self.anchor = tuple(c[M.np.hypot(c[:, 0] - rx, c[:, 1] - ry).argmin()]); self.get_logger().info("[WALL] 다음 벽으로"); return self._next(grid, ox, oy, res, rx, ry, yaw, now) if len(self.done_at) < 8 else self._finish("벽이 너무 많음")
                self.anchor = g; self.goal = g; self.since = now; self._step_count += 1; self.band = (W.lane(k, i), ox, oy); self.get_logger().info(f"[WALL #{self._step_count:03d}] {self._wall_side} 벽 → ({g[0]:.2f}, {g[1]:.2f}) 벽을 따라 {far:.0f} m 앞, 둘레 {tot:.0f} m"); return True

            def _finish(self, why):
                self.phase = "rest"; self.band = None; self._target = None; self.get_logger().info(f"[WALL] {why} → 남은 곳으로"); return False

        def np_min(a, b): return float(M.np.hypot(a[::5, None, 0] - b[None, :, 0], a[::5, None, 1] - b[None, :, 1]).min())
        M.Go2GlobalPlanner = OneSide
elif kind == "controller":
    import go2_local_controller as M

    class Controller(Pausable, M.Go2LocalController):
        def __init__(self, *a, **k): super().__init__(*a, **k); self._gate()

        def _control_tick(self):
            if not self.enabled:
                self._progress_anchor = None; self._recover_until_sim = 0.0; self._smooth_vx = self._smooth_vy = self._smooth_wz = 0.0; return
            super()._control_tick()

        def _publish_cmd(self, vx, wz, vy=0.0):
            """--arc-turn: 거의 제자리에서 크게 돌 때 걸으면서 돈다 (앞이 비면 앞으로, 앞이 막히고 뒤가 비면 뒤로, 둘 다 막히면 원래대로 제자리). 값은 팀원 poc_visual_hospital_fire.py 의 ARC_TURN / KTURN_REV"""
            if ARC and abs(wz) > 0.5 and -0.05 < vx < 0.38:
                np = M.np
                with self._lock: P = np.vstack((self._lidar_obs_xy, self._depth_obs_xy))
                f = P[(P[:, 0] > 0.12) & (np.abs(P[:, 1]) < 0.30), 0]; b = -P[(P[:, 0] < -0.12) & (np.abs(P[:, 1]) < 0.28), 0]; f = float(f.min()) if len(f) else 9.0; b = float(b.min()) if len(b) else 9.0
                back = getattr(self, "_back", False); back = f < (0.95 if back else 0.75) and b > (0.60 if back else 0.75); self._back = back          # 앞뒤로 왔다 갔다 하지 않게 여유를 둔다
                if back: vx, vy = -0.32, 0.0
                elif f >= 0.75: vx = 0.38
            super()._publish_cmd(vx, wz, vy)
    M.Go2LocalController = Controller
else: raise SystemExit(__doc__)
if hasattr(M, "PROJECT_ROOT"): M.PROJECT_ROOT = OUT
sys.exit(M.main())
