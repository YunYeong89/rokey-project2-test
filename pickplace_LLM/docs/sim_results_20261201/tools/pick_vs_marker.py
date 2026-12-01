import sys, os
_LLM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))   # pickplace_LLM (이 파일 기준)
SIM = os.path.join(_LLM, "sim"); PP = os.path.join(SIM, "..", "pickplace_sam3")
sys.path[:0] = [SIM, PP]
import numpy as np, config
import collision as COL
WS = os.path.expanduser("~/cobot1_ws/ws_cobot_pjt/ws_dsr/src")
COL.XACRO = WS + "/rg2/m0609_rg2_bringup/urdf/m0609_with_rg2.urdf.xacro"
COL.PKG = {"dsr_description2": WS + "/doosan-robot2/dsr_description2", "onrobot_rg_description": WS + "/onrobot-ros2/onrobot_rg_description"}
import motion_plan as MP
from logic import pick_place as PP_, sim_world as W
from logic.fixed_shelf import FixedShelf
from robot import sim_arm as SA
shelf = FixedShelf(PP_.load_products(), PP_.item_spec, sys.argv[1])
print("상품 | 집는 자세(TCP) x,y,z | 마커 중심 x,y,z | 차이 dx,dy,dz (mm) | 집는 방법")
for pid, slots in shelf.slots.items():
    s = slots[0]; it = PP_.item_spec(pid, {p["id"]: p for p in PP_.load_products()}[pid])
    g = shelf.grasp(s, it.fragile)
    tcp = np.array(g["pose"][:3]); mk = np.array([s["x"], s["y"], s["z"] + s["height"] / 2])
    d = tcp - mk
    print(f"{pid} | {tcp.round(1).tolist()} | {mk.round(1).tolist()} | {d.round(1).tolist()} | {'정면' if g['front'] else '위에서'}")
# RViz 로봇 모델(URDF)에서 손가락이 TCP(플랜지+L) 대비 어디 있는지
robot = COL.Robot()
q = [0, 0, 90, 0, 90, 90]
for L in (200.0,):
    T = SA.fk(q, tcp=L); z = T[:3, 2]; o = T[:3, 3]
    for w in (110, 82, 66, 40, 0):
        P = robot.points(q, MP.finger_of(w))
        fing = np.concatenate([v for k, v in P.items() if "finger" in k])
        along = (fing - o) @ z
        print(f"폭 {w}mm: 손가락 끝이 TCP(플랜지+{L:.0f}) 보다 {along.max():+.1f}mm (도구 z, +면 더 나감), 손가락 범위 {along.min():+.0f}~{along.max():+.0f}")
