"""위에서 집기만 (상자 없이) — 손가락 끝 ↔ 받침면(탁자 z 0) 최소 거리. 크기는 이 프로세스에서만 바꿔 봄"""
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene_check as SC
import numpy as np, config
from logic import pick_place as PP
from logic.fixed_shelf import FixedShelf
from robot.sim_arm import SimArm
import motion_plan as MP
cases = [("pepero", (75, 25, 155), "세움 (코드 값)"), ("pepero", (155, 75, 25), "눕힘"),
         ("snack_bag", (180, 130, 60), "납작 (코드 값)"), ("snack_bag", (130, 60, 180), "세움")]
shelf_data = json.load(open(sys.argv[1]))
for pid, size, label in cases:
    config.PRODUCT_SPECS[pid] = dict(config.PRODUCT_SPECS[pid], size=size)
    prods = PP.load_products(); info = {p["id"]: p for p in prods}
    sh = FixedShelf(prods, PP.item_spec, sys.argv[1]); s = sh.slot(pid)
    g = sh.grasp(s); it = PP.item_spec(pid, info[pid])
    arm = SimArm(speed=1000); arm._sleep = lambda dt: None
    fr = []
    arm.on_state = lambda q, w: fr.append((list(q), float(w)))
    arm.target_item = dict(s, grip_width=g["grip_width"], T_world=np.eye(4))
    ok = True
    try:
        arm.pick(g["pose"], g["approach_dir"], approach_dist=g["approach_dist"], open_width=g["open_width"])
    except Exception as e:
        ok = f"{type(e).__name__}: {e}"
    sup = SC.COL.Box("받침", [s["x"], s["y"], s["z"] - 10], [200, 200, 10])
    best = (1e9, None)
    for q, w in fr:
        P = SC.robot().points(q, MP.finger_of(w))
        for n, Q in P.items():
            if n.startswith("rg2") and "finger" in n:
                d = float(sup.dist(Q).min())
                if d < best[0]:
                    best = (d, round(w))
    want = s["z"] + it.height - config.PICK_DEPTH
    print(f"{pid} {label} {size}: 집는 TCP z {g['pose'][2]:.0f} (윗면-35 = {want:.0f}{' → MIN_PICK_Z 로 잘림' if want < s['z'] + config.MIN_PICK_Z else ''}), "
          f"쥐는 폭 {g['grip_width']:.0f}{' (상품 폭 ' + str(it.width) + ' > 110)' if it.width > 110 else ''}, 손가락 ↔ 받침면 최소 {best[0]:+.1f}mm (그때 폭 {best[1]}mm), 동작 {ok}")
