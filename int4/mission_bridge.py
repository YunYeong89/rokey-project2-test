#!/usr/bin/env python3
"""관제 ↔ test1 탐색을 잇는 어댑터 하나.

1) /robot1/navigate (NavigateToPose) 액션 서버
   - '탐색' 목표 (x < -40, config/mission_int4.yaml 의 표시용 좌표) → 자율 탐색기를 켜고 그 cmd_vel 을 통과시킨다.
     첫 번째 (-50) 는 1 m 움직이면 성공 (웹이 '탐색 중' 으로 바뀐다), 두 번째 (-51) 는 탐색기가 다 돌았다고 하면 성공.
   - 그 밖의 목표 (기지 복귀, 길 비켜서기) → robot1 의 Nav2 (/robot1/nav2_navigate) 로 넘긴다.
   - 취소 (관제가 멈춤) → 두 속도 명령을 모두 막고 정지. 다시 목표가 오면 이어서 탐색.
2) /robot1/cmd_vel 은 여기서만 나간다: 탐색·이동 모두 Nav2 cmd_vel_nav, 멈춤/heartbeat 누락 → 0
3) /detected_people 에서 새로 확정된 사람만 /victim/candidate 로 한 번씩 (임무 중일 때). 보급로봇을 사람으로 본 것은 뺀다.
   기준: 로봇과 떨어져 3번 이상 봄 + (4번 이상, 또는 신뢰도 0.6 이상이고 2.5초 지남). 사진은 신뢰도가 가장 높을 때의 YOLO 화면.
   /robot2/navigate 도 여기서 받아 Nav2 (/robot2/nav2_navigate) 로 넘긴다: 목표가 가구 틈이면 몸이 들어가는 가장 가까운 자리로 바꾼다.
4) /map → /map_web (1 Hz, Nav2 · 관제용), /map_ui (5초, 웹용). /explorer_path → /robot1/plan (웹 경로 표시)
"""
import array, argparse, json, math, os, threading, time
import uuid
from collections import deque
import cv2, numpy as np, rclpy
from action_msgs.msg import GoalStatus
from clean_map import clean
from ares_interfaces.msg import VictimCandidate
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from int4_common import exploration_bounds, latched_qos
from nav2_runtime import ActionPool, Gate, status_matches
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, String

BOX = exploration_bounds()
LATCH = latched_qos()
ap = argparse.ArgumentParser()
ap.add_argument("--min-conf", type=float, default=0.6)
ap.add_argument("--min-hits", type=int, default=4)
ap.add_argument("--merge", type=float, default=2.0)
ap.add_argument("--robot-radius", type=float, default=1.0, help="보급로봇 둘레 이 안에서 본 사람은 세지 않는다")
ap.add_argument("--map-hz", type=float, default=1.0)
ap.add_argument("--stuck", type=float, default=None, help="Deprecated: set Nav2 progress_checker.movement_time_allowance instead")
ap.add_argument("--home", type=float, nargs=2, default=[3.4, 1.25], help="robot1 기지")
ap.add_argument("--home2", type=float, nargs=2, default=[8.0, -1.6], help="robot2 기지")
ap.add_argument("--stuck-time", type=float, default=20.0, help="탐색 중 이 시간 [시뮬 초] 동안 0.25 m 도 못 가고 돌지도 못하면 몸을 직접 뺀다")
A, ros = ap.parse_known_args()


class Bridge(Node):
    def __init__(self):
        super().__init__("mission_bridge")
        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.command_lock = threading.RLock()
        self.execute_lock = threading.Lock()
        self.execute2_lock = threading.Lock()
        self.nav1_pool, self.nav2_pool = ActionPool(), ActionPool()
        self.nav1_ticket = None
        self.current_robot1_handle = None
        self.gate = Gate(uuid.uuid4().hex, 0, False)
        self.worker_reports = {}
        self.inputs_report = (False, -float("inf"))
        self.last_velocity = -float("inf")
        self.worker_timeout = float(self.declare_parameter("worker_timeout", 1.0).value)
        self.velocity_timeout = float(self.declare_parameter("velocity_timeout", 0.5).value)
        self.handoff_timeout = float(self.declare_parameter("handoff_timeout", 6.0).value)
        if A.stuck is not None:
            self.get_logger().warning("--stuck is not used: configure the Nav2 progress checker")
        self.mode = "stop"
        self.me = None
        self.xy = None
        self.explored = False
        self.state = ""
        self.sent = []
        self.seen = {}
        self.photo = None
        self.map = None
        self.zero = 0
        self.trail2 = deque(maxlen=400)
        self.grid = None
        self.plan2 = []
        self.yaw = 0.0
        self.cmd = self.create_publisher(Twist, "/robot1/cmd_vel", 1)
        self.en = self.create_publisher(Bool, "/robot1/explore_enable", LATCH)
        self.gate_pub = self.create_publisher(String, "/robot1/explore_gate", LATCH)
        self.cand = self.create_publisher(VictimCandidate, "/victim/candidate", 10)
        self.mapp = self.create_publisher(OccupancyGrid, "/map_web", LATCH)
        self.uip = self.create_publisher(OccupancyGrid, "/map_ui", LATCH)
        self.ui = None
        self.planp = self.create_publisher(Path, "/robot1/plan", 2)
        self.nav = ActionClient(self, NavigateToPose, "/robot1/nav2_navigate", callback_group=cb)
        sub = lambda t, n, f, q=10: self.create_subscription(t, n, f, q, callback_group=cb)  # noqa: E731
        sub(Twist, "/robot1/cmd_vel_nav", self.relay_velocity)
        sub(String, "/robot1/explore_planner_status", lambda m: self.worker_reports.__setitem__("planner", (m.data, time.monotonic())))
        sub(String, "/robot1/explore_follower_status", lambda m: self.worker_reports.__setitem__("follower", (m.data, time.monotonic())))
        sub(Bool, "/robot1/nav2_inputs_ready", lambda m: setattr(self, "inputs_report", (m.data, time.monotonic())))
        sub(Odometry, "/robot1/odom", self.on_odom1, Q)
        sub(Bool, "/planner/explore_done", lambda m: setattr(self, "explored", m.data), LATCH)
        sub(Odometry, "/robot2/odom", lambda m: self.trail2.append((time.time(), m.pose.pose.position.x, m.pose.pose.position.y)), Q)
        sub(Path, "/robot2/plan", lambda m: setattr(self, "plan2", [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
        sub(String, "/mission/state", self.on_state)
        sub(String, "/detected_people", self.on_people, LATCH)
        sub(Image, "/go2/person_detector/image_annotated", lambda m: setattr(self, "photo", m), 1)
        sub(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), LATCH)
        sub(Path, "/robot1/plan_nav2_raw", lambda m: self.mode == "nav" and self.planp.publish(m))
        sub(Path, "/explorer_path", lambda m: self.mode == "explore" and self.planp.publish(m), LATCH)
        self.create_timer(1 / A.map_hz, self.relay_map, callback_group=cb)
        self.create_timer(0.1, self.tick, callback_group=cb)
        self.create_timer(0.5, self.send_people, callback_group=cb)
        ActionServer(self, NavigateToPose, "/robot1/navigate", execute_callback=self.execute, cancel_callback=self.cancel_robot1, callback_group=cb)
        self.set_mode("stop")
        # 복귀 보장 · 몸 빼기용: 로봇마다 자리 · 방향 · 라이다 · 지나온 자리 (0.3 m 마다) · 명령
        self.freeing = False
        self.bot = {k: dict(xy=None, yaw=0.0, scan=None, way=[], cmd=c) for k, c in ((1, self.cmd), (2, self.create_publisher(Twist, "/robot2/cmd_vel", 1)))}
        sub(Odometry, "/robot2/odom", self.on_odom2, Q)
        for k in (1, 2):
            sub(LaserScan, f"/robot{k}/scan_nav", lambda m, k=k: self.bot[k].update(scan=m), Q)
        self.nav2 = ActionClient(self, NavigateToPose, "/robot2/nav2_navigate", callback_group=cb)
        self.cur2 = None
        ActionServer(self, NavigateToPose, "/robot2/navigate", execute_callback=self.execute2, cancel_callback=lambda _h: CancelResponse.ACCEPT, callback_group=cb)

    def set_mode(self, mode):
        """Close command forwarding before changing the exploration epoch."""
        with self.command_lock:
            desired = mode == "explore"
            if self.gate.enabled != desired:
                self.gate = Gate(self.gate.session, self.gate.epoch+1, desired)
            self.mode = mode
            self.en.publish(Bool(data=desired))  # compatibility/observability
            self.gate_pub.publish(String(data=self.gate.encode()))
            if mode == "stop":
                self.cmd.publish(Twist())

    def cancel_robot1(self, handle):
        if handle is self.current_robot1_handle:
            self.set_mode("stop")
            self.nav1_pool.cancel_all()
        return CancelResponse.ACCEPT

    def workers_ready(self, idle=False):
        now = time.monotonic()
        return all(name in self.worker_reports
                   and now-self.worker_reports[name][1] < self.worker_timeout
                   and status_matches(self.worker_reports[name][0], self.gate, require_idle=idle)
                   for name in ("planner", "follower"))

    def inputs_ready(self):
        return self.inputs_report[0] and time.monotonic()-self.inputs_report[1] < self.worker_timeout

    def wait_for_handoff(self, alive):
        self.set_mode("stop")
        deadline = time.monotonic()+self.handoff_timeout
        while alive() and rclpy.ok() and time.monotonic() < deadline:
            self.nav1_pool.check_timeouts()
            if self.nav1_pool.fault:
                break
            if self.nav1_pool.idle and self.workers_ready(idle=True):
                return True
            time.sleep(0.02)
        self.get_logger().error("Nav2 hand-off not acknowledged; robot1 remains stopped")
        return False

    def relay_velocity(self, msg):
        with self.command_lock:
            explore_ok = self.mode == "explore" and self.workers_ready()
            nav_ok = (self.mode == "nav" and self.nav1_ticket is not None
                      and self.nav1_ticket.accepted and not self.nav1_ticket.done
                      and not self.nav1_pool.fault)
            if not self.freeing and self.inputs_ready() and (explore_ok or nav_ok):
                self.last_velocity = time.monotonic()
                self.cmd.publish(msg)

    def tick(self):
        # Heartbeat/command loss closes the output. Never leave the simulator
        # holding the last nonzero Twist when a process/server disappears.
        self.nav1_pool.check_timeouts()
        self.nav2_pool.check_timeouts()
        with self.command_lock:
            if self.freeing:          # break_free 가 직접 명령을 내는 동안
                return
            worker_ok = self.mode != "explore" or self.workers_ready()
            if (self.mode == "stop" or not worker_ok or not self.inputs_ready()
                    or self.nav1_pool.fault
                    or time.monotonic()-self.last_velocity > self.velocity_timeout):
                self.cmd.publish(Twist())

    def on_odom1(self, m):
        q = m.pose.pose.orientation
        self.xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.note(1, self.xy, self.yaw)

    def on_odom2(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        self.note(2, (p.x, p.y), math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def note(self, k, xy, yaw):
        b = self.bot[k]
        b["xy"], b["yaw"] = xy, yaw
        if not b["way"] or math.dist(xy, b["way"][-1]) > 0.3:
            b["way"].append(xy)

    def go_home(self, k, client, h, alive, on_accept=None):
        """기지 복귀는 포기하지 않는다: Nav2 가 실패하거나 12초 동안 0.3 m 도 못 가면 몸을 직접 빼고 다시. 새 목표 · 취소 (정지 단추) 가 올 때만 그만둔다"""
        b = self.bot[k]
        pool = self.nav1_pool if k == 1 else self.nav2_pool
        n = 0
        while alive() and rclpy.ok():
            seen = [time.time(), b["xy"]]

            def going():
                if seen[1] is None or b["xy"] and math.dist(b["xy"], seen[1]) > 0.3:
                    seen[:] = [time.time(), b["xy"]]
                return alive() and time.time() - seen[0] < 12.0
            if self.forward(client, h, going, on_accept=on_accept):
                if n:
                    self.get_logger().info(f"robot{k} 복귀 성공 ({n}번 실패한 뒤)")
                return True
            if not alive():
                break
            while alive() and not pool.idle:          # 앞 목표가 정말 끝난 뒤에만 직접 움직인다
                time.sleep(0.05)
            pool.fault = ""
            n += 1
            if b["xy"]:
                self.free(k, n, alive)
        return False

    def free(self, k, n, alive):
        self.freeing = k == 1 or self.freeing
        try:
            self.break_free(k, n, alive)
        finally:
            if k == 1:
                self.freeing = False

    def break_free(self, k, n, alive):
        """Nav2 는 몸 둘레 네모가 물건에 닿아 있으면 어느 쪽으로도 안 움직인다 → 충돌 검사 없이 라이다로 빈 쪽을 골라 옆걸음 · 뒷걸음으로 나온다.
        3번째마다는 왔던 길 (실제로 지나온 자리) 을 되짚어 나온다. 여러 번 실패할수록 더 멀리, 더 세게"""
        b = self.bot[k]; x, y = b["xy"]; far = min(0.5 + 0.2 * n, 1.5); v = min(0.4 + 0.05 * n, 0.6); way = b["way"]; back = next((i for i in range(len(way) - 1, -1, -1) if math.dist(way[i], (x, y)) > 0.8), 0)

        def walk(t, stop, sec):          # 지도 방향 t 로 걷는다 (몸은 돌리지 않음)
            t0 = time.time()
            while time.time() - t0 < sec and alive() and not stop():
                a = t() - b["yaw"]; m = Twist(); m.linear.x, m.linear.y = v * math.cos(a), max(-0.45, min(0.45, v * math.sin(a))); b["cmd"].publish(m); time.sleep(0.05)
            b["cmd"].publish(Twist())
        if n % 3 == 0 and way:
            how = "왔던 길 되짚기"; i = back; end = time.time() + 12
            while i >= 0 and time.time() < end and alive() and math.dist(b["xy"], (x, y)) < 1.0 + 0.5 * n / 3: q = way[i]; walk(lambda: math.atan2(q[1] - b["xy"][1], q[0] - b["xy"][0]), lambda: math.dist(b["xy"], q) < 0.15, 2.5); i -= 1
        else:
            best = []; m = b["scan"]; P = np.zeros((0, 2))
            if m: R = np.array(m.ranges, np.float32); A_ = m.angle_min + np.arange(len(R)) * m.angle_increment; ok = np.isfinite(R) & (R > 0.15) & (R < 4); P = np.stack((R[ok] * np.cos(A_[ok]), R[ok] * np.sin(A_[ok])), 1)
            home = math.atan2(way[back][1] - y, way[back][0] - x) if way else b["yaw"] + math.pi
            for a in np.arange(16) * math.pi / 8:          # 몸 기준 16방향: 폭 0.56 m 길이 얼마나 비었나. 왔던 쪽이면 덤
                u = np.array((math.cos(a), math.sin(a))); f = P @ u; s = np.abs(P @ np.array((-u[1], u[0]))); hit = f[(f > 0.05) & (s < 0.28)]; free = min(float(hit.min()) if len(hit) else 4.0, 2.0) - 0.3; best.append((free + 0.5 * math.cos(a + b["yaw"] - home), a + b["yaw"], free))
            best.sort(reverse=True); pick = best[0] if n < 2 else best[min((n - 1) * 2 % 7, len(best) - 1)]; how = f"라이다로 빈 쪽 {math.degrees(pick[1]) % 360:.0f}도 ({max(pick[2], 0):.1f} m 빔)"; walk(lambda: pick[1], lambda: math.dist(b["xy"], (x, y)) > far, far / v + 1.5)
        self.get_logger().warn(f"robot{k} {n}번째 막힘, ({x:.2f}, {y:.2f}) → {how}, {math.dist(b['xy'], (x, y)):.2f} m 빠져나옴"); time.sleep(0.5)

    def watch_stuck(self, w, alive):
        """탐색 중 걸림: 팀원 코드는 Nav2 BackUp 만 쓰는데, 몸 네모가 물건에 닿아 있으면 그것도 '충돌' 로 거절된다 → 오래 못 움직이면 직접 빼고 탐색을 다시 켠다"""
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.xy is None:
            return
        turned = abs(math.atan2(math.sin(self.yaw - w["yaw"]), math.cos(self.yaw - w["yaw"]))) if w["xy"] else 9
        if w["xy"] is None or math.dist(self.xy, w["xy"]) > 0.25 or turned > 0.5:
            if w["bad"] is None or math.dist(self.xy, w["bad"]) > 1.5:
                w["n"] = 0
            w.update(xy=self.xy, yaw=self.yaw, t=t)
            return
        if t - w["t"] < A.stuck_time:
            return
        w["n"] += 1
        w["bad"] = self.xy
        if self.wait_for_handoff(alive) and alive():
            self.free(1, w["n"], alive)
        if alive():
            self.set_mode("explore")
        w.update(xy=None)


    def relay_map(self):
        if self.map is not None:
            m, self.map = clean(self.map), None
            self.grid = m
            self.mapp.publish(m)
            a = np.array(m.data, np.int8) >= 0
            t = time.time()
            # 웹용 (/map_ui): 5초에 한 번, 본 넓이가 1 m2 넘게 바뀌었을 때만 (웹이 받을 때마다 이벤트 한 줄을 남긴다). 웹은 map_load_time 이 같으면 같은 지도로 보고 다시 그리지 않는다
            if self.ui is None or (t - self.ui[0] > 5 and (a.size != self.ui[1].size or np.count_nonzero(a != self.ui[1]) * m.info.resolution ** 2 > 1)):
                self.ui = (t, a)
                self.uip.publish(self.small(m))

    def small(self, m):
        """병원 전체 지도 (157만 칸) 는 웹으로 보내기에 크다 → 2 x 2 칸을 하나로 (벽이 하나라도 있으면 벽)"""
        m.info.map_load_time = self.get_clock().now().to_msg()
        if m.info.width * m.info.height < 600000: return m
        a = np.array(m.data, np.int8).reshape(m.info.height, m.info.width); h, w = (v // 2 * 2 for v in a.shape); a = a[:h, :w].reshape(h // 2, 2, w // 2, 2).max((1, 3)); u = OccupancyGrid(); u.header = m.header; u.info.map_load_time = m.info.map_load_time; u.info.origin = m.info.origin
        u.info.resolution = m.info.resolution * 2; u.info.width, u.info.height = w // 2, h // 2; u.data = array.array("b", a.tobytes()); return u

    def execute(self, h):
        token = object()
        self.me = token
        result = NavigateToPose.Result()
        alive = lambda: self.me is token and not h.is_cancel_requested
        ok = False
        with self.execute_lock:
            if not alive():
                h.canceled() if h.is_cancel_requested else h.abort()
                return result
            self.current_robot1_handle = h
            p = h.request.pose.pose.position
            explore = p.x < -40 and p.y < -40          # 병원 전체는 x 가 -48 까지 있다
            home = not explore and math.dist((p.x, p.y), A.home) < 0.4
            # Consecutive -50/-51 sentinel goals keep the current exploration
            # epoch. Other transitions cancel and drain BOTH worker action pools.
            continuing = explore and self.mode == "explore" and self.nav1_pool.idle
            ready = continuing or self.wait_for_handoff(alive)
            while home and not ready and alive() and rclpy.ok():          # 복귀는 포기하지 않는다
                ready = self.wait_for_handoff(alive)
            if ready and alive():
                if explore:
                    start = self.xy
                    self.set_mode("explore")
                    stuck = dict(xy=None, yaw=0.0, t=0.0, n=0, bad=None)
                    while alive() and rclpy.ok():
                        time.sleep(0.1)
                        self.watch_stuck(stuck, alive)
                        ok = (bool(start and self.xy and math.dist(start, self.xy) > 1.0)
                              if p.x > -50.5 else self.explored)
                        if ok:
                            break
                else:
                    if (self.xy and math.dist(self.xy, (p.x, p.y)) < 1.2
                            and math.dist((p.x, p.y), A.home) > 0.4):
                        aside = self.aside()
                        if aside:
                            p.x, p.y = aside
                    go = (lambda **q: self.go_home(1, self.nav, h, alive, **q)) if home else (lambda **q: self.forward(self.nav, h, alive, **q))
                    ok = go(on_accept=lambda: self.set_mode("nav"))
            if self.me is token and not (explore and ok and p.x > -50.5 and alive()):
                self.set_mode("stop")
            # Cancellation wins even when a success result races it.
            if h.is_cancel_requested:
                h.canceled()
            elif ok and self.me is token:
                h.succeed()
            else:
                h.abort()
        return result

    def forward(self, client, h, alive, on_accept=None):
        """Forward a mission goal without losing late acceptance/cancel races."""
        pool = self.nav1_pool if client is self.nav else self.nav2_pool
        if pool.fault or not pool.idle:
            return False
        deadline = time.monotonic()+5.0
        while alive() and rclpy.ok() and not client.server_is_ready():
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.02)
        if not alive() or not rclpy.ok():
            return False
        ticket = pool.send(client, h.request)
        if client is self.nav:
            self.nav1_ticket = ticket
        opened = False
        while not ticket.done and rclpy.ok():
            pool.check_timeouts()
            if not alive() or pool.fault:
                pool.cancel(ticket)
                break
            if ticket.accepted and not opened:
                opened = True
                if on_accept is not None:
                    on_accept()
            time.sleep(0.02)
        if not ticket.done:
            pool.cancel(ticket)
            deadline = time.monotonic()+self.handoff_timeout
            while rclpy.ok() and not ticket.done and time.monotonic() < deadline:
                pool.check_timeouts()
                time.sleep(0.02)
            if not ticket.done:
                pool.fault = pool.fault or "mission action did not cancel; ownership unknown"
        pool.take_events()
        return bool(ticket.done and ticket.status == GoalStatus.STATUS_SUCCEEDED and alive())

    def execute2(self, h):
        token = object()
        self.cur2 = token
        result = NavigateToPose.Result()
        alive = lambda: self.cur2 is token and not h.is_cancel_requested
        with self.execute2_lock:
            p = h.request.pose.pose.position
            home = math.dist((p.x, p.y), A.home2) < 0.4
            fitted = self.fit(p.x, p.y)
            if fitted:
                p.x, p.y = fitted
            ok = alive() and (self.go_home(2, self.nav2, h, alive) if home else self.forward(self.nav2, h, alive))
            if h.is_cancel_requested:
                h.canceled()
            elif ok:
                h.succeed()
            else:
                h.abort()
        return result

    def fit(self, x, y, need=0.45):
        """(x, y) 둘레 need [m] 가 비어 있지 않으면, 보급로봇이 갈 수 있는 곳 가운데 가장 가까운 넉넉한 자리 (2.5 m 안). 그대로 괜찮으면 None"""
        g = self.grid
        if g is None or not self.trail2:
            return None
        i = g.info
        k = 2
        res = i.resolution * k
        a = np.array(g.data, np.int8).reshape(i.height, i.width)
        ok = cv2.distanceTransform(((a >= 0) & (a < 90)).astype(np.uint8), cv2.DIST_L2, 5)[::k, ::k] * i.resolution
        cell = lambda px, py: (int((py - i.origin.position.y) / res), int((px - i.origin.position.x) / res))
        go = (ok > 0.33).astype(np.uint8)
        _n, L = cv2.connectedComponents(go, connectivity=4)
        s = cell(*self.trail2[-1][1:])
        box = L[max(0, s[0]-4):s[0]+5, max(0, s[1]-4):s[1]+5]
        ids = box[box > 0]
        if not len(ids):
            return None
        mine = L == np.bincount(ids).argmax()
        t = cell(x, y)
        if 0 <= t[0] < ok.shape[0] and 0 <= t[1] < ok.shape[1] and mine[t] and ok[t] >= need:
            return None
        yy, xx = np.mgrid[:ok.shape[0], :ok.shape[1]]
        X, Y = i.origin.position.x + xx * res, i.origin.position.y + yy * res
        d = np.hypot(X - x, Y - y)
        d[~mine | (ok < need)] = 99
        m = np.unravel_index(d.argmin(), d.shape)
        return (float(X[m]), float(Y[m])) if d[m] < 2.5 else None

    def aside(self):
        """보급로봇이 갈 길에서 1 m 넘게 떨어진 가장 가까운 자리 (보급로봇을 지나치지 않고 갈 수 있는 곳만)"""
        g, T = self.grid, self.trail2
        if g is None or not T or not self.plan2:
            return None
        i = g.info
        k = 2
        res = i.resolution * k
        a = np.array(g.data, np.int8).reshape(i.height, i.width)
        ok = cv2.distanceTransform((a == 0).astype(np.uint8), cv2.DIST_L2, 5)[::k, ::k] * i.resolution
        yy, xx = np.mgrid[:ok.shape[0], :ok.shape[1]]
        X, Y = i.origin.position.x + xx * res, i.origin.position.y + yy * res
        r2 = T[-1][1:]
        way = np.ones(ok.shape, np.uint8)
        c = [(int((x - i.origin.position.x) / res), int((y - i.origin.position.y) / res)) for x, y in [r2] + self.plan2]
        cv2.polylines(way, [np.array(c, np.int32)], False, 0)
        off = cv2.distanceTransform(way, cv2.DIST_L2, 5) * res
        go = (ok > 0.33) & (np.hypot(X - r2[0], Y - r2[1]) > 0.7)
        s = (int((self.xy[1] - i.origin.position.y) / res), int((self.xy[0] - i.origin.position.x) / res))
        seen = np.zeros_like(go)
        q = deque([s])
        seen[s] = True
        while q:
            u, v = q.popleft()
            if ok[u, v] > 0.4 and off[u, v] > 1.0:
                return float(X[u, v]), float(Y[u, v])
            for d, e in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n, o = u + d, v + e
                if 0 <= n < go.shape[0] and 0 <= o < go.shape[1] and not seen[n, o] and (go[n, o] or math.hypot(n - s[0], o - s[1]) * res < 0.4):
                    seen[n, o] = True
                    q.append((n, o))
        return None

    def on_state(self, m):
        if m.data in ("IDLE", "INITIALIZING"):
            self.sent.clear()
            self.explored = False
        self.state = m.data

    def on_people(self, m):
        """사람마다: 처음 본 시각, 마지막 값, 보급로봇과 떨어져 있을 때 본 횟수, 가장 잘 보인 사진 (YOLO 가 로봇을 사람으로 보는 일이 있다)"""
        t = time.time()
        for p in json.loads(m.data):
            e = self.seen.setdefault(p["id"], dict(t=t, p=None, good=0, photo=None, conf=0.0))
            old = e["p"]
            new = p["hits"] - (old["hits"] if old else 0)
            e["p"] = p
            if new > 0:
                near = any(math.dist((p["map_x"], p["map_y"]), q[1:]) < A.robot_radius for q in self.trail2 if t - q[0] < 4.0)
                if not near:
                    e["good"] += new
                if p["confidence"] > e["conf"] or e["photo"] is None:
                    e["conf"], e["photo"] = p["confidence"], self.photo

    def send_people(self):
        if self.state in ("", "IDLE", "INITIALIZING", "DONE", "ERROR", "RETURNING"):
            return
        for pid, e in list(self.seen.items()):
            p = e["p"]
            x, y, c = p["map_x"], p["map_y"], p["confidence"]
            if not (BOX[0] - 0.4 < x < BOX[1] + 0.8 and BOX[2] - 0.3 < y < BOX[3] + 0.8):
                continue          # 건물 밖 (깊이가 사람을 지나 벽 너머로 잡힌 것)
            if e["good"] < 3 or (e["good"] < A.min_hits and (c < A.min_conf or time.time() - e["t"] < 2.5)) or any(pid == i or math.dist((x, y), q) < A.merge for i, q in self.sent):
                continue
            m = VictimCandidate()
            m.id = int(pid)
            m.pose.header.frame_id = "map"
            m.pose.header.stamp = self.get_clock().now().to_msg()
            m.pose.pose.position.x = x
            m.pose.pose.position.y = y
            m.pose.pose.orientation.w = 1.0
            m.confidence = float(c)
            m.source = "rgb+depth"
            ph = e["photo"]
            if ph is not None:
                ok, j = cv2.imencode(".jpg", np.frombuffer(ph.data, np.uint8).reshape(ph.height, ph.width, 3), [cv2.IMWRITE_JPEG_QUALITY, 80])
                m.snapshot.format = "jpeg"
                m.snapshot.data = j.tobytes()
            self.sent.append((pid, (x, y)))
            self.cand.publish(m)
            self.get_logger().info(f"후보 {pid} ({x:.2f}, {y:.2f}) 신뢰도 {c:.2f} 본 횟수 {p['hits']}")


rclpy.init(args=ros)
n = Bridge()
ex = MultiThreadedExecutor(12)
ex.add_node(n)
try:
    ex.spin()
except KeyboardInterrupt:
    pass
finally:
    n.set_mode("stop")
    n.nav1_pool.cancel_all()
    n.nav2_pool.cancel_all()
    ex.shutdown()
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
