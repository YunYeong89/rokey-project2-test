"""실제 코드(PickPlace + box_extra)를 가상 팔로 돌리며, 매 순간 로봇 메시(m0609 · RG2 · 손목 카메라)와
상자 벽(높이 200 + 접은 비닐 5, 두께 18) · 이미 넣은 상품 사이 최소 거리를 잰다. (sim/collision.py 의 메시)
  python3 mesh_check.py 주문 ...      (sim_tool 경로 패치 포함)"""
import contextlib, io, json, math, os, sys
_LLM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))   # pickplace_LLM (이 파일 기준)
SIM = os.path.join(_LLM, "sim")
PP_DIR = os.path.join(SIM, "..", "pickplace_sam3")
sys.path[:0] = [SIM, PP_DIR]
import numpy as np
import config
config.BASKET_CENTER[:3] = [500.0, 6.0, 10.0]; config.BASKET_YAW = 90.0; config.BASKET_CENTER[5] = -90.0
config.SIM_BAG_WALL, config.SIM_WALL_THICK = config.BOX_WALL_HEIGHT + config.BOX_RIM_EXTRA, config.BOX_WALL_THICK
import collision as COL
WS = os.path.expanduser("~/cobot1_ws/ws_cobot_pjt/ws_dsr/src")
COL.XACRO = WS + "/rg2/m0609_rg2_bringup/urdf/m0609_with_rg2.urdf.xacro"
COL.PKG = {"dsr_description2": WS + "/doosan-robot2/dsr_description2", "onrobot_rg_description": WS + "/onrobot-ros2/onrobot_rg_description"}
import motion_plan as MP
import robot_server as RS
from robot.robot_arm import MotionError, PlaceFailed

SHELF = sys.argv[1]
robot = COL.Robot()
walls = COL.bag_walls(config)
HAND = lambda n: n.startswith("rg2") or n in ("camera", "link_6", "link_5")


def item_box(p):
    if p.pid in ("cola", "cider", "cup_ramen", "pineapple", "tuna_can") and not p.stackable:   # 눕힌 캔 = 누운 원통
        yaw = math.radians(config.BASKET_YAW + (90.0 if p.dv > p.du else 0.0))
        ax = np.array([math.cos(yaw), math.sin(yaw), 0.0]); x = np.array([0, 0, 1.0]); y = np.cross(ax, x)
        r = min(p.du, p.dv) / 2
        return MP.Cyl("상품:" + p.pid, [p.x, p.y, config.BASKET_CENTER[2] + p.base + r], r, max(p.du, p.dv) / 2, np.column_stack([x, y, ax]))
    if p.pid in ("cola", "cider", "cup_ramen", "pineapple", "tuna_can"):
        return MP.Cyl("상품:" + p.pid, [p.x, p.y, config.BASKET_CENTER[2] + (p.base + p.top) / 2], min(p.du, p.dv) / 2, (p.top - p.base) / 2)
    return COL.Box("상품:" + p.pid, [p.x, p.y, config.BASKET_CENTER[2] + (p.base + p.top) / 2],
                   [p.du / 2, p.dv / 2, (p.top - p.base) / 2], math.radians(config.BASKET_YAW))


for order in sys.argv[2:]:
    items = {k: int(v) for k, v in (s.split("=") for s in order.split(","))}
    b = RS.SimBackend(1.0, lambda *a: None, shelf_file=SHELF)
    b.view_moves = False
    b.before_pick = lambda slot: b.arm.home()
    log = []
    b.arm._sleep = lambda dt: None
    b.arm.on_state = lambda q, w: log.append((list(q), w, [item_box(p) for p in b.pp.placed]))
    b.pp.use_box_guard()
    buf = io.StringIO()
    err = ""
    with contextlib.redirect_stdout(buf):
        try:
            done, skipped = b.pack(items, lambda *a, **k: None)
        except Exception as e:
            done, skipped, err = {}, [], f"{type(e).__name__}: {e}"
    wall_min, item_min, prev = 1e9, 1e9, None
    worst, worst_item = ("", ""), ""
    for q, w, boxes in log:
        if prev is not None and np.abs(np.array(q) - prev[0]).max() < 0.5 and abs(w - prev[1]) < 3 and len(boxes) == prev[2]:
            continue
        prev = (np.array(q), w, len(boxes))
        pts = robot.points(q, MP.finger_of(w))
        for n, P in pts.items():
            if not HAND(n):
                continue
            d = min(float(x.dist(P).min()) for x in walls)
            if d < wall_min:
                wall_min, worst = d, (n, "벽")
            if boxes:
                d = min(float(x.dist(P).min()) for x in boxes)
                if d < item_min:
                    item_min, worst_item = d, n
    print(json.dumps(dict(order=order, done=done, skipped=skipped, error=err, hand_wall_min=round(wall_min, 1),
                          hand_item_min=None if item_min > 1e8 else round(item_min, 1), worst_part=worst[0], item_part=worst_item), ensure_ascii=False), flush=True)
