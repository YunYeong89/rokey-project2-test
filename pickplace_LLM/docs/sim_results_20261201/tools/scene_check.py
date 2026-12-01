"""기록한 움직임(관절 · 그리퍼 폭 · 쥔 상품 · 상자 안 상품 · 매대 상품)을 로봇 메시로 다시 보며 파고든 깊이를 잰다.
대상: 탁자(z<0), 매대 판, 상품 받침면(매대 칸 · 탁자), 상자 벽, 상자 안 상품, 매대에 남은 상품. 손(link_5 · link_6 · 카메라 · RG2) + 쥔 상품.
  frames: [{t, q, w, held, placed, shelf, phase}]  — held: {pid, length, width, height, T_world(4x4 list)}"""
import math, os, sys
_LLM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))   # pickplace_LLM (이 파일 기준)
SIM = os.path.join(_LLM, "sim")
sys.path[:0] = [SIM, os.path.join(SIM, "..", "pickplace_sam3")]
import numpy as np
import config
import collision as COL
WS = os.path.expanduser("~/cobot1_ws/ws_cobot_pjt/ws_dsr/src")
COL.XACRO = WS + "/rg2/m0609_rg2_bringup/urdf/m0609_with_rg2.urdf.xacro"
COL.PKG = {"dsr_description2": WS + "/doosan-robot2/dsr_description2", "onrobot_rg_description": WS + "/onrobot-ros2/onrobot_rg_description"}
import motion_plan as MP
ROUND = {"cola", "cider", "cup_ramen", "pineapple", "tuna_can"}
HAND = lambda n: n.startswith("rg2") or n in ("camera", "link_6", "link_5")
_robot = None


def robot():
    global _robot
    if _robot is None:
        _robot = COL.Robot()
    return _robot


def statics(shelf_data):
    config.SIM_BAG_WALL, config.SIM_WALL_THICK = config.BOX_WALL_HEIGHT + config.BOX_RIM_EXTRA, config.BOX_WALL_THICK
    out = [("상자벽", w) for w in COL.bag_walls(config)]
    out.append(("탁자", COL.Box("탁자", [394, 10, -300], [670, 328, 300])))            # 사진 배치의 탁자 (윗면 z 0)
    for p in shelf_data.get("planks", []):
        out.append(("매대판", COL.plank_box(f"판{p['z']}", p)))
    for pid, d in shelf_data.get("products", {}).items():                               # 상품 받침면 (칸이 판 밖이어도)
        for s in d["slots"]:
            z = s[2] if len(s) == 3 else d["z"]
            out.append(("받침면", COL.Box("받침", [s[0], s[1], z - 10], [70, 70, 10])))
    return out


def placed_obs(placed):
    out = []
    fz, yaw = config.BASKET_CENTER[2], math.radians(config.BASKET_YAW)
    for p in placed:
        if p["pid"] in ROUND and not p["stackable"]:
            a = yaw + (math.pi / 2 if p["dv"] > p["du"] else 0.0)
            ax = np.array([math.cos(a), math.sin(a), 0.0]); x = np.array([0, 0, 1.0])
            r = min(p["du"], p["dv"]) / 2
            out.append(MP.Cyl(p["pid"], [p["x"], p["y"], fz + p["base"] + r], r, max(p["du"], p["dv"]) / 2, np.column_stack([x, np.cross(ax, x), ax])))
        elif p["pid"] in ROUND:
            out.append(MP.Cyl(p["pid"], [p["x"], p["y"], fz + (p["base"] + p["top"]) / 2], min(p["du"], p["dv"]) / 2, (p["top"] - p["base"]) / 2))
        else:
            out.append(COL.Box(p["pid"], [p["x"], p["y"], fz + (p["base"] + p["top"]) / 2], [p["du"] / 2, p["dv"] / 2, (p["top"] - p["base"]) / 2], yaw))
    return out


def shelf_obs(slots):
    out = []
    for s in slots:
        c = [s["x"], s["y"], s["z"] + s["height"] / 2]
        if s["pid"] in ROUND:
            out.append(MP.Cyl(s["pid"], c, s["width"] / 2, s["height"] / 2))
        else:
            out.append(COL.Box(s["pid"], c, [s["length"] / 2, s["width"] / 2, s["height"] / 2]))
    return out


def held_points(h):
    T = np.array(h["T_world"], float)
    L, W, H = h["length"], h["width"], h["height"]
    if h["pid"] in ROUND:
        t = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        ring = np.c_[np.cos(t), np.sin(t)] * W / 2
        P = np.concatenate([np.c_[ring * k, np.full(len(t), z)] for z in np.linspace(-H / 2, H / 2, 9) for k in (1.0, 0.5)])
    else:
        P = COL.box_points((-L / 2, -W / 2, -H / 2), (L / 2, W / 2, H / 2), 10.0)
    return P @ T[:3, :3].T + T[:3, 3]


def analyze(frames, shelf_data, skip_same=True):
    """→ {분류: (최소 거리 mm, 그 순간 t, phase, 부위)} — 음수 = 파고듦"""
    st = statics(shelf_data)
    best = {}
    prev = None
    for f in frames:
        key = (tuple(np.round(f["q"], 1)), round(f["w"]), len(f["placed"]), len(f["shelf"]), f["held"] is not None)
        if skip_same and key == prev:
            continue
        prev = key
        pts = {n: P for n, P in robot().points(f["q"], MP.finger_of(f["w"])).items() if HAND(n)}
        if f["held"] is not None:
            pts["쥔상품"] = held_points(f["held"])
        groups = {}
        for cat, ob in st:
            groups.setdefault(cat, []).append(ob)
        groups["상자안상품"] = placed_obs(f["placed"])
        groups["매대상품"] = shelf_obs(f["shelf"])
        for cat, obs in groups.items():
            if not obs:
                continue
            for n, P in pts.items():
                if cat == "받침면" and n == "쥔상품":
                    continue                                            # 쥔 상품이 제 받침면에 닿는 건 당연 (집는 순간)
                d = min(float(o.dist(P).min()) for o in obs)
                k = f"{'쥔상품' if n == '쥔상품' else '손'}↔{cat}"
                if k not in best or d < best[k][0]:
                    best[k] = (round(d, 1), round(f["t"], 1), f.get("phase", ""), n)
    return best
