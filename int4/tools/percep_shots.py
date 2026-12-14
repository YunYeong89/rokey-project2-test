"""② 오프라인 자료: 병원 장면의 사람 6명 (자세마다 2명) 둘레에서 앞 120도 카메라와 어안을 같은 자리에 놓고 찍는다 (로봇 없음). 라이다 높이 광선 720줄도 남긴다.
~/isaacsim/python.sh percep_shots.py <결과 폴더>"""
import json, math, sys, time
from pathlib import Path
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); H = Path(__file__).resolve().parent; sys.path[:0] = [str(H), str(H.parent)]
PEOPLE = "5.2,0.2,200,stand;-3.2,-1.2,20,stand;7.6,-0.9,170,side;-7.8,2.6,30,side;1.2,-1.0,120,prone;-5.4,0.4,250,prone"; sys.argv = [sys.argv[0], "--headless"]
import sim_2robots as S, camrig as C                   # noqa: E402,E401
import numpy as np, omni.usd, cv2                      # noqa: E402,E401
import omni.replicator.core as rep                     # noqa: E402
from pxr import Gf, UsdGeom, UsdLux                    # noqa: E402
T1, app = S.T1, S.app


def people(stage):
    T1.HOSPITAL_PEOPLE_SPAWNS = tuple((f"Person_{i+1}", *map(float, p.split(",")[:2]), 0.0, float(p.split(",")[2])) for i, p in enumerate(PEOPLE.split(";"))); T1.spawn_hospital_people(stage, T1.get_assets_root_path()); body = []
    for i, p in enumerate(PEOPLE.split(";")):
        x, y, w, pose = p.split(","); x, y, t = float(x), float(y), math.radians(float(w)); u = {"side": (math.cos(t), math.sin(t)), "prone": (math.sin(t), -math.cos(t))}.get(pose)
        if u:
            ch = UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/HospitalPeople/Person_{i+1}/Character")); old = ch.GetOrderedXformOps(); up = ch.AddTranslateOp(opSuffix="lie"); up.Set(Gf.Vec3d(0, 0, .22 if pose == "side" else .14)); r = (ch.AddRotateYOp if pose == "side" else ch.AddRotateXOp)(opSuffix="lie"); r.Set(90.0); ch.SetXformOpOrder([up, r, *old])
        body.append(dict(pose=pose, pts=[[x + k * u[0], y + k * u[1], .2] for k in (.3, .8, 1.3)] if u else [[x, y, z] for z in (.4, .9, 1.4)]))
    return body


def solid_people(stage):
    """사람 캐릭터에는 충돌 모양이 없어 광선이 뚫고 지나간다 → 보이는 메시 그대로 충돌 모양을 붙인다 (int4-bench 의 solid_people 과 같다)"""
    from pxr import Usd, UsdPhysics; n = 0
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/HospitalPeople"), Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)):
        if p.IsInstance(): p.SetInstanceable(False)
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/HospitalPeople")):
        if p.IsA(UsdGeom.Mesh): UsdPhysics.CollisionAPI.Apply(p); UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr("none"); n += 1
    print("SOLID", n, flush=True)


def camera(stage, path, c):
    """광학 좌표 카메라. 위치 · 방향은 place 로"""
    from isaacsim.sensors.camera import Camera
    p = UsdGeom.Camera.Define(stage, path); p.CreateClippingRangeAttr(Gf.Vec2f(.05, 50)); p.CreateHorizontalApertureAttr(20.955); p.CreateVerticalApertureAttr(20.955 * c.h / c.w); p.CreateFocalLengthAttr(20.955 / 2 / math.tan(math.radians(min(c.fov, 120) / 2))); op = p.AddTransformOp()
    if c.fish:
        q = p.GetPrim(); q.ApplyAPI("OmniLensDistortionFthetaAPI"); q.GetAttribute("omni:lensdistortion:model").Set("ftheta")
        for k, v in dict(k0=0.0, k1=1 / c.f, k2=0.0, k3=0.0, k4=0.0, maxFov=c.fov, nominalWidth=float(c.w), nominalHeight=float(c.h), opticalCenter=Gf.Vec2f(c.cx, c.cy)).items(): q.GetAttribute(f"omni:lensdistortion:ftheta:{k}").Set(v)
    rp = rep.create.render_product(path, (c.w, c.h)); an = {k: rep.AnnotatorRegistry.get_annotator(n) for k, n in (("rgb", "rgb"), ("depth", "distance_to_camera" if c.fish else "distance_to_image_plane"))}; [a.attach([rp]) for a in an.values()]; return op, an


def place(op, c, x, y, z, yaw):
    a = math.radians(yaw); W = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]); R = W @ c.R; e = np.array([x, y, z]) + W @ np.array(c.at); M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2] = R[:, 0], -R[:, 1], -R[:, 2]; M[:3, 3] = e; op.Set(Gf.Matrix4d(*M.T.flatten().tolist())); return e


def main():
    ctx = omni.usd.get_context(); ctx.open_stage(T1.HOSPITAL_USD)
    for _ in range(5): app.update()
    st = ctx.get_stage(); T1.prune_hospital_scene(st); body = people(st); solid_people(st); (out / "body.json").write_text(json.dumps(body)); w = S.World(stage_units_in_meters=1.0, physics_dt=1 / 200, rendering_dt=1 / 50); cams = [C.FRONT, C.FISH]; rig = [(c, *camera(st, f"/World/Rig_{c.name}", c)) for c in cams]; w.reset(); w.play()
    for x in (6, 2, -2, -6): L = UsdLux.SphereLight.Define(st, f"/World/L{x + 6}"); L.CreateRadiusAttr(.08); L.CreateIntensityAttr(15000.0); L.AddTranslateOp().Set(Gf.Vec3d(x, 0, 2.2))
    from omni.physx import get_physx_scene_query_interface
    sq = get_physx_scene_query_interface(); [w.step(render=True) for _ in range(60)]; log = []; z0 = .38; rng = np.random.default_rng(35)
    ray = lambda p, d, L: (lambda h: h["distance"] if h["hit"] else np.inf)(sq.raycast_closest(tuple(map(float, p)), tuple(map(float, d)), float(L)))  # noqa: E731
    # 그림이 몇 프레임 늦게 나오나
    op, an = rig[0][1:]; place(op, C.FRONT, 3, 0, z0, 0); [w.step(render=True) for _ in range(12)]; a = np.asarray(an["rgb"].get_data()).astype(int); place(op, C.FRONT, 3, 0, z0, 180); lag = []
    for k in range(6): w.step(render=True); b = np.asarray(an["rgb"].get_data()).astype(int); lag.append(round(float(np.abs(b - a).mean()), 1))
    print("LAG 카메라를 돌린 뒤 프레임별 그림 변화", lag, flush=True); n = 0
    for i, P in enumerate(body):
        c = np.mean(P["pts"], 0)
        for dist in (1.2, 2.0, 3.0, 4.5):
            for th in np.arange(0, 360, 30) + rng.uniform(0, 30):
                t = math.radians(th); x, y = c[0] + dist * math.cos(t), c[1] + dist * math.sin(t); e = np.array([x, y, z0 + .06])
                if not (-11 < x < 9 and -2 < y < 9) or any(ray((x, y, zz), (math.cos(q), math.sin(q), 0), .45) < .45 for zz in (.15, .45) for q in np.arange(0, 6.28, .785)): continue
                v = [np.array(q) - e for q in P["pts"]]; clear = sum(ray(e, u / np.linalg.norm(u), np.linalg.norm(u) - .45) >= np.linalg.norm(u) - .45 for u in v)
                if clear < 2: continue
                for off in (0, 25, 45, 55):
                    s = rng.choice((-1, 1)); yaw = math.degrees(math.atan2(c[1] - y, c[0] - x)) - s * off; ex = []
                    for cam, op, an in rig: ex.append(place(op, cam, x, y, z0, yaw))
                    for _ in range(12): w.step(render=True)
                    for cam, op, an in rig:
                        cv2.imwrite(str(out / f"{n:04d}_{cam.name}.png"), cv2.cvtColor(np.asarray(an["rgb"].get_data())[:, :, :3].astype(np.uint8), cv2.COLOR_RGB2BGR))
                        if n % 10 == 0: np.save(out / f"{n:04d}_{cam.name}_depth.npy", np.asarray(an["depth"].get_data()).astype(np.float32))
                    A = math.radians(yaw) - math.pi + np.arange(720) * math.pi / 360; np.save(out / f"{n:04d}_scan.npy", np.array([ray((x, y, .47), (math.cos(q), math.sin(q), 0), 12) for q in A], np.float32)) if off == 0 else None
                    log.append(dict(n=n, who=i, pose=P["pose"], dist=dist, off=int(s * off), x=x, y=y, yaw=yaw)); n += 1
    (out / "shots.json").write_text(json.dumps(log)); print("SHOTS", n, flush=True)


try: main()
except Exception:
    import traceback; traceback.print_exc()
finally: app.close()
