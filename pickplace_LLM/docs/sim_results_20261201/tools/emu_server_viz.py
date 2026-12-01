"""두산 에뮬레이터(virtual bringup) + 실제 코드 경로 robot_server --fixed-shelf (FixedShelfBackend + DoosanArm) + RViz 마커
  BOX="500,6,90,10" python3 emu_server_viz.py 매대파일

이 프로세스 안에서만 바꾸는 것 (저장소 코드는 그대로):
  - positions.json 이 없어 '봉투 바닥 중심' · '다시 잡는 곳' 을 티칭한 것으로 표시 (상자 = BOX, 다시 잡는 곳 = config 예시값)
  - 그리퍼 명령: 실물 OnRobot 드라이버는 0.1mm 단위, 에뮬레이터 gripper_virtual_node 는 손가락 관절 rad → rad 로 바꿔 보냄
  - 그림: 쥔 상품은 그리퍼를 따라, 집으러 가는 동안 매대 상품은 제자리에, 놓은 상품은 기록될 때까지 놓은 자리에 (밀면 손가락 앞에서 같이)
"""
import math, os, sys
_LLM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))   # pickplace_LLM (이 파일 기준)
PP_DIR = os.path.join(_LLM, "pickplace_sam3")
sys.path.insert(0, PP_DIR); os.chdir(PP_DIR)
import config
if os.environ.get("BOX"):
    x, y, yaw, z = (float(v) for v in os.environ["BOX"].split(","))
    config.BASKET_CENTER[:3], config.BASKET_YAW = [x, y, z], yaw
    if yaw == 90.0:
        config.BASKET_CENTER[5] = -90.0
config.UNTAUGHT_POSITIONS = [n for n in config.UNTAUGHT_POSITIONS if n != "봉투 바닥 중심"]
config.STAGE_TAUGHT = True
import numpy as np
import robot_server as RS
from logic import sim_world as W
from robot import sim_arm as SA

LO, HI = SA.FINGER_RANGE
OUT = os.environ.get("REC_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results"))


class _Tee:
    """출력은 그대로 + 마지막 '[...]' 줄(지금 하는 동작)을 기억"""
    def __init__(self, real):
        self.real, self.phase, self.lines, self.mark = real, "", [], 0

    def write(self, s):
        for line in s.splitlines():
            t = line.strip()
            if t.startswith("[") or t.startswith("🛑") or t.startswith("⚠"):
                self.phase = t[:90]
                self.lines.append(t)
        return self.real.write(s)

    def flush(self):
        self.real.flush()


TEE = _Tee(sys.stdout)
sys.stdout = TEE


def width_to_rad(w):
    return LO + (1.0 - min(max(float(w), 0.0), SA.GRIPPER_OPEN) / SA.GRIPPER_OPEN) * (HI - LO)


_init = RS.RobotServer.__init__


def init(self, args):
    _init(self, args)
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import JointState
    b = self.backend
    arm, g = b.arm, b.arm.gripper
    arm.held, arm.target_item, self.q = None, None, list(config.JREADY)
    self.loose = None                                         # 놓았지만 아직 기록 전인 상품 {held..., T_world}
    self.n_placed = 0

    def on_js(m):
        d = dict(zip(m.name, m.position))
        if all(f"joint_{k}" in d for k in range(1, 7)):
            self.q = [np.degrees(d[f"joint_{k}"]) for k in range(1, 7)]
    self.node.create_subscription(JointState, "/dsr01/joint_states", on_js, 10)
    L = arm.guard.L if arm.guard is not None else config.GRIPPER_LENGTH
    arm.tcp_matrix = lambda: SA.fk(self.q, tcp=L)

    # ---- 그리퍼 명령: 0.1mm → rad (에뮬레이터 전용)
    send0 = g._send
    self.grip_vis = None

    self.cmd_w = 110.0

    def send(command):
        c = str(command)
        self.cmd_w = 110.0 if c == "o" else (0.0 if c == "c" else self.cmd_w)
        if c not in ("o", "c"):
            mm = float(c) / 10.0
            if self.grip_vis is not None:                     # 쥐기: 상품 폭에서 멈춘 것처럼 (실물은 힘 제한으로 상품에서 멈춤)
                mm, self.grip_vis = self.grip_vis, None
            self.cmd_w = mm
            c = f"{width_to_rad(mm):.4f}"
        return send0(c)
    g._send = send

    grip0, rel0, open0 = g.grip, g.release, g.open_to

    def grip(*a, **k):
        it = arm.target_item
        self.grip_vis = it.get("grip_width") if it else None
        ok = grip0(*a, **k)
        if it is not None and "T_world" in it:
            it["T_tcp_item"] = np.linalg.inv(arm.tcp_matrix()) @ it["T_world"]
        arm.held, arm.target_item = it, None
        self.loose = None
        return ok

    def let_go():
        h = arm.held
        if h is not None and "T_tcp_item" in h:
            self.loose = dict(h, T_world=arm.tcp_matrix() @ h["T_tcp_item"])
            self.n_placed = len(b.pp.placed)
        arm.held = None

    def release(*a, **k):
        let_go()
        return rel0(*a, **k)

    def open_to(w, *a, **k):
        if arm.held is not None and float(w) > arm.held.get("grip_width", 0.0) + 4.0:
            let_go()
        return open0(w, *a, **k)
    g.grip, g.release, g.open_to = grip, release, open_to

    markers0 = b.markers

    def markers():
        out = markers0()
        tcp = arm.tcp_matrix()
        it = arm.target_item                                  # 집으러 가는 중: 매대에 그대로
        if it is not None and "T_world" in it:
            t, sc = W._shape(it["pid"], it["length"], it["width"], it["height"])
            M = it["T_world"]
            out.append({"ns": "target", "id": 0, "type": t, "pos": tuple(float(v) / 1000 for v in M[:3, 3]),
                        "quat": W._quat(M[:3, :3]), "scale": sc, "color": W.COLORS["shelf_item"]})
        else:
            out.append({"ns": "target", "id": 0, "type": "delete"})
        if self.loose is not None and len(b.pp.placed) > self.n_placed:
            self.loose = None                                 # 기록됨 → 넣은 상품으로 그려짐
        lo = self.loose
        if lo is not None:
            M = lo["T_world"]
            if g.width is not None and float(getattr(g, "width", 110.0)) < 5.0 and lo["pid"] in W.ROUND:   # 닫은 손가락으로 미는 중
                a = math.radians(config.BASKET_YAW)
                eu = np.array([math.cos(a), math.sin(a)])
                ctr = np.array(config.BASKET_CENTER[:2], float)
                uc, ut = float((M[:2, 3] - ctr) @ eu), float((tcp[:2, 3] - ctr) @ eu)
                r = lo["width"] / 2
                touch = r + 20.0
                if abs(uc - ut) < touch and tcp[2, 3] - config.BASKET_CENTER[2] < 2 * r + 60:
                    uc = ut + math.copysign(touch, uc - ut)
                    lim = config.BASKET_SIZE[0] / 2 - r
                    uc = max(-lim, min(lim, uc))
                    M = M.copy()
                    M[:2, 3] = ctr + (M[:2, 3] - ctr) - ((M[:2, 3] - ctr) @ eu) * eu + uc * eu
                    lo["T_world"] = M
            t, sc = W._shape(lo["pid"], lo["length"], lo["width"], lo["height"])
            out.append({"ns": "loose", "id": 0, "type": t, "pos": tuple(float(v) / 1000 for v in M[:3, 3]),
                        "quat": W._quat(M[:3, :3]), "scale": sc, "color": W.COLORS["floor"]})
        else:
            out.append({"ns": "loose", "id": 0, "type": "delete"})
        return out
    b.markers = markers
    self.pub_mk = self.node.create_publisher(MarkerArray, RS.TOPIC_MARKERS, 10)
    self.MarkerArray, self.mk_types = MarkerArray, (Marker, Point, ColorRGBA, Time())
    self.node.create_timer(0.1, self.publish_markers)                     # 10Hz

    # ---- 기록 (주문마다 → out/emu_rec_<번호>.pkl, 끝난 뒤 scene_check 로 메시 검사)
    import pickle, time as _t
    self.rec, self.rec_on, self.n_order = [], False, 0

    def snap():
        if not self.rec_on:
            return
        h = arm.held
        held = None
        if h is not None and "T_tcp_item" in h:
            held = dict(pid=h["pid"], length=h["length"], width=h["width"], height=h["height"],
                        T_world=(arm.tcp_matrix() @ h["T_tcp_item"]).tolist())
        w = h["grip_width"] if h is not None else float(self.cmd_w)
        self.rec.append(dict(t=_t.time() - self.t0, q=list(self.q), w=w, held=held,
                             placed=[dict(pid=p.pid, x=p.x, y=p.y, du=p.du, dv=p.dv, base=p.base, top=p.top, stackable=p.stackable) for p in b.pp.placed],
                             shelf=b.shelf.visible_slots(), phase=TEE.phase))
    self.node.create_timer(0.05, snap)                                     # 20Hz
    run0, status0 = self.run_order, self.status
    self.last_status = {}

    def status(**kw):
        self.last_status = kw
        return status0(**kw)
    self.status = status

    def run_order(oid, items):
        self.n_order += 1
        self.rec, self.t0, self.rec_on = [], _t.time(), True
        self.last_status = {}
        try:
            return run0(oid, items)
        finally:
            self.rec_on = False
            pickle.dump(dict(items=items, frames=self.rec, status=self.last_status, sec=_t.time() - self.t0,
                             log=list(TEE.lines[TEE.mark:])),
                        open(os.path.join(OUT, f"emu_rec_{self.n_order:02d}.pkl"), "wb"))
            TEE.mark = len(TEE.lines)
    self.run_order = run_order


RS.RobotServer.__init__ = init
print(f"[emu] 상자 {config.BASKET_CENTER} yaw {config.BASKET_YAW} 크기 {config.BASKET_SIZE} 벽 {config.BOX_WALL_HEIGHT}", flush=True)
RS.main(["--fixed-shelf", sys.argv[1], "--gripper", "ros", "--priority", "weight", "--yes"] + sys.argv[2:])
