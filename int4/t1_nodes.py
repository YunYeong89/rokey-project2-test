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
kind = sys.argv.pop(1); NAV2 = "--nav2" in sys.argv; NAV2 and sys.argv.remove("--nav2"); SLAM_ON = "--slam-on" in sys.argv; SLAM_ON and sys.argv.remove("--slam-on"); OUT = Path(os.path.expanduser(os.environ.get("INT4_OUT", "~/ares_logs/int4"))); OUT.mkdir(parents=True, exist_ok=True)
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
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
elif kind == "planner":
    import go2_global_planner as M

    _astar = M.astar_2d; M.astar_2d = lambda b, c, s, g, max_expansions=400000: _astar(b, c, s, g, max_expansions)      # 원본 한도 6만 칸은 30 m 넘게 돌아가는 길에서 모자라 '길 없음' 이 된다

    class Planner(Pausable, M.Go2GlobalPlanner):
        def __init__(self, *a, **k):
            b = list(map(float, os.environ.get("INT4_BOUNDS", "-11.5,9.0,-2.2,9.5").split(","))); k.update(explore_x_bounds=tuple(b[:2]), explore_y_bounds=tuple(b[2:]))
            super().__init__(*a, **k); self._gate(); self.lap = 0; self.prev = None; self.eye = None; self.tried = []; self.said = False; self.again = False; self.big = 0.0; self.shut_t = None; self.cleaned = None; self.ppl = []; self.again_seen = {}; self.create_subscription(String, "/detected_people", lambda m: setattr(self, "ppl", json.loads(m.data)), LATCH); self.done = self.create_publisher(Bool, "/planner/explore_done", LATCH)

        def on_gate(self, on):
            if on:          # 다시 시작: 지금 자리에서 새로 고른다 (쉬는 동안 시간 초과로 목표가 버려지지 않게)
                with self._lock: self._pending_request = None
                self._target = None; self._dead_end_check_until_sim = 0.0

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
            x, y, a = p; th = a + M.np.deg2rad(M.np.linspace(-40, 40, 81)); r = M.np.arange(0.3, 4.5, 0.05)[:, None]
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
    if NAV2:
        from action_msgs.msg import GoalStatus
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient

        class Nav2Planner(Planner):
            """--explore nav2: 어디로 갈지만 고르고 (frontier, 안 본 곳), 길과 이동은 Nav2 에 맡긴다. 목표는 벽 · 가구에서 0.8 m 떨어진 가장 가까운 자리로 옮긴다"""
            def __init__(self, *a, **k):
                super().__init__(*a, **k); self.ac = ActionClient(self, NavigateToPose, "/robot1/nav2_navigate"); self.asked = None; self.h = None; self.n = 0; self.again = {}

            def on_gate(self, on):
                super().on_gate(on)
                if not on: self._drop()

            def _drop(self):
                self.n += 1; self.asked = None
                if self.h: self.h.cancel_goal_async(); self.h = None

            def _off_wall(self, t):
                """t 에서 2 m 안, 지금 자리에서 이어진 빈칸 가운데 벽에서 0.8 m 넘게 떨어진 가장 가까운 자리. 없으면 가장 넉넉한 자리"""
                np = M.np; m = self._map_msg; i = m.info; res = i.resolution; g = np.asarray(m.data, np.int8).reshape(i.height, i.width); d = cv2.distanceTransform(((g >= 0) & (g < 90)).astype(np.uint8), cv2.DIST_L2, 5) * res
                _n, L = cv2.connectedComponents((d > 0.35).astype(np.uint8), connectivity=4); p = self._get_robot_pose(); r, c = int((p[1] - i.origin.position.y) / res), int((p[0] - i.origin.position.x) / res); box = L[max(0, r - 8):r + 9, max(0, c - 8):c + 9]; ids = box[box > 0]
                yy, xx = np.mgrid[:i.height, :i.width]; X, Y = i.origin.position.x + (xx + .5) * res, i.origin.position.y + (yy + .5) * res; far = np.hypot(X - t[0], Y - t[1]); b, e = self._x_bounds, self._y_bounds; ok = (far < 2.0) & (L > 0) & (X > b[0] - .4) & (X < b[1] + .4) & (Y > e[0] - .4) & (Y < e[1] + .4)
                if len(ids): ok &= L == np.bincount(ids).argmax()
                if not ok.any(): return t
                best = np.where(ok & (d >= 0.8), far, 99.0)
                if best.min() > 50: best = np.where(ok, -d, 99.0)
                v, u = np.unravel_index(best.argmin(), best.shape); return float(X[v, u]), float(Y[v, u])

            def _plan_tick(self):
                super()._plan_tick(); self._dead_end_check_until_sim = 0.0          # 막다른 곳 둘러보기는 DWA 가 하는 동작이라 쓰지 않는다
                if not self.enabled: return
                t = self._target
                if t is None: self._drop() if self.asked else None; return
                if t == self.asked or not self.ac.server_is_ready(): return
                k = (round(t[0], 1), round(t[1], 1)); self.again[k] = self.again.get(k, 0) + 1
                if self.again[k] > 3: self._drop(); self._over(False, self.n); return          # 보급로봇에게 비켜 주느라 같은 곳을 되풀이한다 (예: 보급로봇 기지 자리) → 버린다
                self._drop(); self.asked = t; n = self.n; s = self._off_wall(t); q = NavigateToPose.Goal(); q.pose.header.frame_id = "map"; q.pose.header.stamp = self.get_clock().now().to_msg(); q.pose.pose.position.x, q.pose.pose.position.y = s; q.pose.pose.orientation.w = 1.0
                self.get_logger().info(f"[NAV2] 목표 ({t[0]:.2f}, {t[1]:.2f}) → 벽에서 떨어진 ({s[0]:.2f}, {s[1]:.2f})"); self.ac.send_goal_async(q).add_done_callback(lambda f: self._sent(f.result(), n))

            def _sent(self, h, n):
                if n != self.n: h.accepted and h.cancel_goal_async(); return          # 그 사이 목표가 바뀌었다
                if not h.accepted: self._over(False, n); return
                self.h = h; h.get_result_async().add_done_callback(lambda f: self._over(f.result().status == GoalStatus.STATUS_SUCCEEDED, n))

            def _over(self, ok, n):
                if n != self.n or self._target is None: return
                self.get_logger().info("[NAV2] 도착" if ok else "[NAV2] 못 감 → 다른 곳"); self.h = None; self.asked = None
                if not self._in_patrol_mode: self._blacklist.append(self._target)          # 간 곳도 다시 고르지 않는다 (더 볼 것이 남았으면 순찰에서 간다)
                else: self.tried += self._patrol_waypoints; self._patrol_waypoints = []          # 순찰 지점도 같은 곳을 또 고르지 않는다
                self._target = None
        M.Go2GlobalPlanner = Nav2Planner
elif kind == "controller":
    import go2_local_controller as M

    class Controller(Pausable, M.Go2LocalController):
        def __init__(self, *a, **k): super().__init__(*a, **k); self._gate()

        def _control_tick(self):
            if not self.enabled:
                self._progress_anchor = None; self._recover_until_sim = 0.0; self._smooth_vx = self._smooth_vy = self._smooth_wz = 0.0; return
            super()._control_tick()
    M.Go2LocalController = Controller
else: raise SystemExit(__doc__)
if hasattr(M, "PROJECT_ROOT"): M.PROJECT_ROOT = OUT
sys.exit(M.main())
