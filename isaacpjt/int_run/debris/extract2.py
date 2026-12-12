"""장면의 충돌체를 높이 0.05~0.50 m 띠로 위에서 투영 (PhysX overlap). 칸마다 어떤 물체인지도 저장. Isaac python, headless.
   결과: raw.npz (병원 칸 bool, 잔해 칸별 물체 번호 목록), items.json (물체별 높이 · 크기 · 위치)"""
import json, os, sys, time
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, omni.usd, carb
from pxr import Usd, UsdGeom, UsdPhysics, Gf
from isaacsim.core.api import World
import omni.physx
TAG = os.environ["TAG"]; OUT = os.path.expanduser("~/ares_int_run/debris"); USD = os.path.expanduser("~/ares-bridge-test/isaacpjt/scenes/hospital_fire_disaster.usd")
carb.settings.get_settings().set("/rtx/flow/enabled", False)
ctx = omni.usd.get_context(); ctx.open_stage(USD)
for _ in range(10): app.update()
stage = ctx.get_stage(); items = []
xc = UsdGeom.XformCache()
for grp in ("Collapse", "OverturnedProps", "Chunks", "Rubble", "Embers"):
    root = stage.GetPrimAtPath(f"/World/Disaster/{grp}")
    for p in root.GetChildren():
        pts = []; col = 0
        for q in Usd.PrimRange(p, Usd.TraverseInstanceProxies()):
            if q.HasAPI(UsdPhysics.CollisionAPI): col += 1
            if grp == "Rubble": continue
            m = np.array(xc.GetLocalToWorldTransform(q))
            if q.IsA(UsdGeom.Mesh):
                v = UsdGeom.Mesh(q).GetPointsAttr().Get()
                if v is None or not len(v): continue
                v = np.array(v, float)
            elif q.IsA(UsdGeom.Gprim):
                e = UsdGeom.Gprim(q).ComputeLocalBound(0, "default").ComputeAlignedRange() if False else UsdGeom.Boundable(q).ComputeUntransformedBound(0, "default").ComputeAlignedRange()
                a, b = e.GetMin(), e.GetMax(); v = np.array([[x, y, z] for x in (a[0], b[0]) for y in (a[1], b[1]) for z in (a[2], b[2])])
            else: continue
            pts.append((np.c_[v, np.ones(len(v))] @ m)[:, :3])
        it = {"path": str(p.GetPath()), "group": grp, "colliders": col}
        refs = p.GetMetadata("references")
        if refs: it["asset"] = os.path.basename(str(refs.GetAddedOrExplicitItems()[0].assetPath))
        if pts:
            v = np.vstack(pts); lo, hi = v.min(0), v.max(0)
            it.update(zmin=float(lo[2]), zmax=float(hi[2]), size=[float(x) for x in hi - lo], center=[float(x) for x in (hi + lo) / 2])
        items.append(it)
# 브리지와 같은 코드로 치운다 (LIST: 추가로 뺄 목록), spawn 1.55 m 안의 큰 잔해도 브리지처럼 뺀다
import sys, math; sys.path.insert(0, os.path.expanduser("~/ares-bridge-test/isaacpjt/scripts")); import debris_filter
gone = debris_filter.select(stage, True, 0.10, os.environ.get("LIST", ""))
for g in ("OverturnedProps", "Collapse"):
    for p in stage.GetPrimAtPath(f"/World/Disaster/{g}").GetChildren():
        t = xc.GetLocalToWorldTransform(p).ExtractTranslation()
        if any(math.hypot(t[0]-x, t[1]-y) < 1.55 for x, y in ((6.5, 6.5), (17., 5.))) and p.GetPath() not in gone: gone.append(p.GetPath())
for p in gone: stage.RemovePrim(p)
print("[X] 제거", len(gone), "내려놓음", debris_filter.settle(stage), flush=True)
if stage.GetPrimAtPath("/World/Disaster/FlowFire"): stage.RemovePrim("/World/Disaster/FlowFire")
w = World(stage_units_in_meters=1.0, physics_dt=.005, rendering_dt=.02); w.reset(); w.step(render=False)
sq = omni.physx.get_physx_scene_query_interface()
R, OX, OY, W, H = .05, -46.57500228881836, -4.175000286102295, 1540, 880
idx = {it["path"]: i for i, it in enumerate(items)}
hosp = np.zeros((H, W), bool); cells = []; names = {}
t = time.time(); cur = []
def rep(h):
    cur.append(h.collision); return True
for r in range(H):
    y = OY + (r + .5) * R
    for c in range(W):
        cur.clear(); n = sq.overlap_box((R/2, R/2, .225), (OX + (c + .5) * R, y, .275), (0., 0., 0., 1.), rep, False)
        for s in set(cur):
            if s.startswith("/World/Disaster/"):
                cells.append((r, c, idx["/".join(s.split("/")[:5])]))
            else:
                hosp[r, c] = True; k = "/".join(s.split("/")[:4]); names.setdefault(k, []).append((r, c))
    if r % 100 == 0: print("[X] row", r, f"{time.time()-t:.0f}s", flush=True)
hn = sorted(names); hc = np.array([(r, c, i) for i, k in enumerate(hn) for r, c in names[k]], np.int32)
np.savez_compressed(f"{OUT}/raw_{TAG}.npz", hosp=hosp, cells=np.array(cells, np.int32).reshape(-1, 3), hcells=hc)
0 and json.dump(dict(items=items, hospital=hn), None, indent=0)
print("[X] done", len(items), hosp.sum(), len(cells), flush=True); app.close()
