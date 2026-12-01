"""정면 집기: 이웃 상품과 손 · 쥔 상품이 10mm 이상 떨어지려면 매대에서 상품 사이 간격(겉면 ~ 겉면)이 몇 mm 필요한지 (로봇 메시)
집기 동작 전체 (대기 자세 → 다가가기 → 집기 → 15mm 들기 → 빼기) 를 가상 팔로 기록, 이웃 원통을 x 로 옮겨 가며 최소 거리"""
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene_check as SC
import numpy as np, config
from logic import pick_place as PP
from logic.fixed_shelf import FixedShelf
from robot.sim_arm import SimArm
import motion_plan as MP
NEED = 10.0
shelf_file = sys.argv[1]
prods = PP.load_products(); info = {p["id"]: p for p in prods}
sh = FixedShelf(prods, PP.item_spec, shelf_file)
FRONT = ["cola", "cider", "cup_ramen", "pineapple"]
dims = {p: PP.item_spec(p, info[p]) for p in FRONT}
res = {}
for t in FRONT:
    s = dict(sh.slot(t)); s["x"], s["y"] = 0.0, -800.0                      # 같은 판 · 같은 방향, x 만 0 으로
    g = sh.grasp(s)
    arm = SimArm(speed=1000); arm._sleep = lambda dt: None
    fr = []
    arm.on_state = lambda q, w: fr.append((list(q), float(w)))
    arm.target_item = dict(s, grip_width=g["grip_width"], T_world=np.eye(4))
    arm.pick(g["pose"], g["approach_dir"], approach_dist=g["approach_dist"], lift=g["lift"], joint_approach=True, open_width=g["open_width"])
    P = []
    for q, w in fr[::2]:
        P += [v for n, v in SC.robot().points(q, MP.finger_of(w)).items() if SC.HAND(n)]
    P = np.concatenate(P)
    it = dims[t]
    for nb in FRONT:
        nd = dims[nb]
        rn, hn = nd.width / 2, nd.height
        out = {}
        for side in (1.0, -1.0):
            def gap_at(gap):                                                # 겉면 간격 gap 일 때 손 ↔ 이웃 원통 최소 거리
                cx = side * (it.width / 2 + gap + rn)
                rad = np.hypot(P[:, 0] - cx, P[:, 1] - s["y"]) - rn
                ax = np.abs(P[:, 2] - (s["z"] + hn / 2)) - hn / 2
                d = np.c_[rad, ax]
                return float((np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)).min())
            lo, hi = 0.0, 200.0
            for _ in range(25):
                m = (lo + hi) / 2
                lo, hi = (m, hi) if gap_at(m) < NEED else (lo, m)
            out["+x" if side > 0 else "-x"] = (round(hi, 1), round(gap_at(30.0), 1))
        res[(t, nb)] = out
    print(f"{t}: 벌림 {g['open_width']:.0f}mm, 쥐는 높이 바닥 위 {g['pose'][2] - s['z']:.0f}mm, 프레임 {len(fr)}", flush=True)
print("집는 상품 → 이웃 | 필요 간격 +x쪽 / -x쪽 (mm) | 간격 30mm 일 때 최소 거리 +x / -x")
for (t, nb), o in res.items():
    print(f"{t} → {nb} | {o['+x'][0]} / {o['-x'][0]} | {o['+x'][1]} / {o['-x'][1]}")
