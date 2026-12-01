"""쥐는 순간 손(RG2 링크별) ↔ 쥐는 상품 자체 사이 거리 (음수 = 손이 상품 안으로 들어감). 쥐는 폭 = 상품 폭"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene_check as SC
import numpy as np, config
from logic import pick_place as PP
from logic.fixed_shelf import FixedShelf
from robot.sim_arm import SimArm, fk
import motion_plan as MP
prods = PP.load_products(); info = {p["id"]: p for p in prods}
sh = FixedShelf(prods, PP.item_spec, sys.argv[1])
for pid in ["cola", "cider", "cup_ramen", "pineapple", "pepero"]:
    s = sh.slot(pid); g = sh.grasp(s)
    arm = SimArm(speed=1000); arm._sleep = lambda dt: None
    q = arm.ik_nearest(g["pose"])
    it = PP.item_spec(pid, info[pid])
    if pid in SC.ROUND:
        item = MP.Cyl(pid, [s["x"], s["y"], s["z"] + it.height / 2], it.width / 2, it.height / 2)
    else:
        item = SC.COL.Box(pid, [s["x"], s["y"], s["z"] + it.height / 2], [it.length / 2, it.width / 2, it.height / 2])
    for w, label in ((g["open_width"] or 110.0, "다가갈 때 벌림"), (g["grip_width"], "쥔 폭")):
        P = SC.robot().points(q, MP.finger_of(w))
        worst = sorted((float(item.dist(v).min()), n) for n, v in P.items() if SC.HAND(n))[:4]
        print(f"{pid} {label} {w:.0f}mm: " + ", ".join(f"{n} {d:+.1f}" for d, n in worst), flush=True)
