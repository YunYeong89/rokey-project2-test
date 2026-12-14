"""걷는 정책 시험: 로봇 한 대에 정해진 명령 순서를 주고 50 Hz 로 재고 1배속 영상을 찍는다. 로봇 계산은 sim_2robots.py 의 Robot 을 그대로 쓴다 (ROS 없음).

    ~/isaacsim/python.sh int4/tools/gait_test.py --policy mixed74k|flat_sprint|rough_fast --scene team|flat|debris --out <폴더>
장면  team   = 평지, 팀원 정답 영상과 같은 명령 (전진 0.5 10초, 제자리 회전 0.8 5초)
      flat   = 평지, 전진 · 제자리 회전 · 옆걸음 · 멈췄다 출발 5번 (방향을 잡아 주지 않는다)
      debris = 병원 로비의 낮은 잔해 (4~14 cm) 위를 0.5 m/s 로 6.5 m, 5번 (자리 5곳). 길에서 벗어나지 않게 방향만 조금 잡아 준다 (두 정책 같은 식)
결과  <장면>.csv (50 Hz), <장면>.json (구간별 지표), <장면>.mp4
지표  발 미끄러짐 = 디딤 (접촉 힘 > 1 N) 중 발 수평 이동 합 / 발 수 / 몸이 움직인 거리 (isaacpjt/isaaclab_check/gait_metrics.py 와 같은 정의), 떨림 = 50 Hz 한 칸마다 관절 목표가 바뀐 양의 RMS [rad]"""
import argparse, csv, json, math, sys, time
from pathlib import Path
ap = argparse.ArgumentParser(); ap.add_argument("--policy", default="mixed74k"); ap.add_argument("--scene", choices=("team", "flat", "debris"), required=True); ap.add_argument("--out", required=True); ap.add_argument("--no-film", action="store_true")
ap.add_argument("--grip", type=float, default=0.0, help="평지 바닥 마찰 (0 = PhysX 기본 0.5, 병원 바닥과 같음)")
G = ap.parse_args(); O = Path(G.out).expanduser(); O.mkdir(parents=True, exist_ok=True)
H = Path(__file__).resolve().parent; sys.path[:0] = [str(H), str(H.parent)]; sys.argv = [sys.argv[0], "--headless", "--no-people", "--policy", G.policy]
import sim_2robots as S                                # noqa: E402  (Isaac 이 켜진다)
import numpy as np, omni.usd                           # noqa: E402,E401
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
from isaacsim.core.prims import RigidPrim              # noqa: E402
from simfilm import SimFilm                            # noqa: E402
ST = (0, 0, 0); FEET = ("FL", "FR", "RL", "RR"); NAME = {"mixed74k": "mixed_74k (지금)", "flat_sprint": "flat_sprint (팀원)", "rough_fast": "rough_fast (팀원)"}[G.policy]
SEQ = {"team": [(1, ST, "서 있기"), (10, (.5, 0, 0), "전진 0.5"), (2, ST, "멈춤 1"), (5, (0, 0, .8), "제자리 회전 0.8"), (1, ST, "멈춤 2")],
       "flat": [(1, ST, "서 있기"), (10, (.2, 0, 0), "전진 0.2"), (10, (.5, 0, 0), "전진 0.5"), (10, (1, 0, 0), "전진 1.0"), (2, ST, "멈춤 1"), (5, (0, 0, .5), "제자리 회전 0.5"), (5, (0, 0, 1), "제자리 회전 1.0"), (2, ST, "멈춤 2"), (5, (0, .25, 0), "옆걸음 왼쪽 0.25"), (5, (0, -.25, 0), "옆걸음 오른쪽 0.25")]
               + [x for i in range(5) for x in ((2, ST, f"정지 {i+1}"), (2, (.6, 0, 0), f"출발 {i+1}"))] + [(2, ST, "정지 6")]}
LANES = (1.3, 1.4, 1.5, 1.6, 1.7); X0, X1, LIMIT = 3.0, -3.5, 25.0


class Feet:
    """발마다 디딤 여부와 디딤 중 미끄러진 거리. 물리 스텝마다 접촉 보고를 읽는다"""
    def __init__(self, stage, root):
        from omni.physx import get_physx_simulation_interface
        self.sim = get_physx_simulation_interface(); self.root = root; self.paths = [f"{root}/{f}_foot" for f in FEET]; self.imp = np.zeros(4); self.old = None; self.slip = 0.0
        for p in self.paths: PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(p)).CreateThresholdAttr().Set(0.0)

    def bind(self): self.view = RigidPrim(self.paths, name="feet"); self.view.initialize()

    def update(self, dt):
        head, data = self.sim.get_contact_report(); imp = np.zeros(4)
        for h in head:
            a, b = (str(PhysicsSchemaTools.intToSdfPath(x)) for x in (h.actor0, h.actor1))
            for me, other in ((a, b), (b, a)):
                if me in self.paths and not other.startswith(self.root + "/"): imp[self.paths.index(me)] += sum(math.sqrt(sum(c * c for c in data[k].impulse)) for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data))
        on = imp / dt > 1.0; p = np.asarray(self.view.get_world_poses()[0])[:, :2]
        if self.old is not None: both = on & self.old[0]; self.slip += float(np.linalg.norm(p - self.old[1], axis=1)[both].sum())
        self.old = (on, p.copy()); return on


def flat_stage():
    omni.usd.get_context().new_stage(); st = omni.usd.get_context().get_stage(); UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); UsdGeom.Xform.Define(st, "/World")
    UsdLux.DomeLight.Define(st, "/World/Dome").CreateIntensityAttr(900.0); sun = UsdLux.DistantLight.Define(st, "/World/Sun"); sun.CreateIntensityAttr(2200.0); sun.AddRotateXYZOp().Set(Gf.Vec3f(45, -30, 0))
    f = UsdGeom.Cube.Define(st, "/World/Floor"); f.CreateSizeAttr(1.0); f.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.25)); f.AddScaleOp().Set(Gf.Vec3f(120, 120, 0.5)); f.CreateDisplayColorAttr([(0.22, 0.25, 0.28)]); UsdPhysics.CollisionAPI.Apply(f.GetPrim())
    for i in range(-30, 31):                           # 1 m 눈금 (보기용, 충돌 없음)
        for k in (0, 1): c = UsdGeom.Cube.Define(st, f"/World/Grid/l{k}_{i+30}"); c.CreateSizeAttr(1.0); c.AddTranslateOp().Set(Gf.Vec3d(*((i, 0) if k else (0, i)), 0.0005)); c.AddScaleOp().Set(Gf.Vec3f(*((.02, 60) if k else (60, .02)), .001)); c.CreateDisplayColorAttr([(0.5, 0.55, 0.6)])
    if G.grip:
        m = UsdShade.Material.Define(st, "/World/Grip"); a = UsdPhysics.MaterialAPI.Apply(m.GetPrim()); a.CreateStaticFrictionAttr(G.grip); a.CreateDynamicFrictionAttr(G.grip); PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim()).CreateFrictionCombineModeAttr("max")
        UsdShade.MaterialBindingAPI.Apply(f.GetPrim()).Bind(m, UsdShade.Tokens.strongerThanDescendants, "physics")
    return st


def stats(rows, skip):
    """한 구간의 지표. 속도 평균 · 오차는 처음 skip 초를 뺀다"""
    if not rows: return {}
    h = [r for r in rows if r["t"] >= rows[0]["t"] + skip] or rows; A = {k: np.array([r[k] for r in h], float) for k in h[0] if k != "phase"}
    d = float(sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(rows, rows[1:]))); slip = rows[-1]["slip"] - rows[0]["slip"]
    out = {"초": round(rows[-1]["t"] - rows[0]["t"] + .02, 2), "명령": [round(float(A[k].mean()), 3) for k in ("wvx", "wvy", "wwz")], "실제": [round(float(A[k].mean()), 3) for k in ("vx", "vy", "wz")],
           "오차": [round(float(np.abs(A[a].mean() - A[b].mean())), 3) for a, b in (("vx", "wvx"), ("vy", "wvy"), ("wz", "wwz"))], "오차rms": [round(float(np.sqrt(((A[a] - A[b]) ** 2).mean())), 3) for a, b in (("vx", "wvx"), ("vy", "wvy"), ("wz", "wwz"))],
           "넘어짐": rows[-1]["falls"] - rows[0]["falls"], "roll최대": round(float(np.abs(A["roll"]).max()), 1), "pitch최대": round(float(np.abs(A["pitch"]).max()), 1), "roll평균": round(float(np.abs(A["roll"]).mean()), 2), "pitch평균": round(float(np.abs(A["pitch"]).mean()), 2),
           "몸높이": round(float(A["h"].mean()), 3), "떨림": round(float(np.sqrt((A["jit"] ** 2).mean())), 4), "몸흔들림": round(float(np.sqrt((A["wx"] ** 2 + A["wy"] ** 2).mean())), 3), "이동m": round(d, 2), "미끄러짐": round(slip / 4 / d, 3) if d > .3 else None, "정책ms": round(float(np.median(A["ms"])), 2), "높이광선ms": round(float(np.median(A["scan_ms"])), 2)}
    return out


def main():
    if G.scene == "debris":
        ctx = omni.usd.get_context(); ctx.open_stage(S.T1.HOSPITAL_USD)
        for _ in range(5): S.app.update()
        stage = ctx.get_stage(); S.T1.prune_hospital_scene(stage)
    else: stage = flat_stage()
    world = S.World(stage_units_in_meters=1.0, physics_dt=1 / 200, rendering_dt=1 / 50); r = S.Robot(1, (X0, LANES[0], math.pi) if G.scene == "debris" else (0, 0, 0))
    r.build(stage, world, S.T1.get_assets_root_path() + "/Isaac/Robots/Unitree/Go2/go2.usd"); feet = Feet(stage, r.path); film = None if G.no_film else SimFilm(stage, str(O / f"{G.scene}.mp4"))
    if G.scene == "debris":
        for i, x in enumerate((2.5, 0, -2.5)): L = UsdLux.SphereLight.Define(stage, f"/World/FilmLight{i}"); L.CreateRadiusAttr(.1); L.CreateIntensityAttr(60000.0); L.AddTranslateOp().Set(Gf.Vec3d(x, .2, 2.2))
    world.reset(); r.ready(); feet.bind(); world.add_physics_callback("walk", lambda dt: r.physics()); world.add_physics_callback("feet", lambda dt: feet.update(dt)); world.play(); world.step(render=True); r.read()
    from omni.physx import get_physx_scene_query_interface
    sq = get_physx_scene_query_interface(); rows, trials = [], []; w = None; t0 = time.time(); s0 = world.current_time; warm = s0; last = [r.target.copy()]

    def ground():
        z = float(r.pos[2])
        for _ in range(6):
            h = sq.raycast_closest((float(r.pos[0]), float(r.pos[1]), z), (0., 0., -1.), 2.0)
            if not h["hit"]: return 0.0
            if not str(h["collision"]).startswith(r.path + "/"): return float(h["position"][2])
            z = float(h["position"][2]) - .02
        return 0.0

    def step(want, phase, note=""):
        nonlocal w
        r.want[:] = want; r.cmd[:] = .65 * r.cmd + .35 * r.want; n0 = r.falls; world.step(render=film is not None); r.read(); t = world.current_time - s0
        R = r.R; row = dict(t=t, phase=phase, wvx=want[0], wvy=want[1], wwz=want[2], x=r.pos[0], y=r.pos[1], z=r.pos[2], h=r.pos[2] - ground(), yaw=r.yaw, vx=r.v[0], vy=r.v[1], wz=r.w[2], wx=r.w[0], wy=r.w[1], roll=math.degrees(math.atan2(R[2, 1], R[2, 2])), pitch=math.degrees(math.asin(max(-1, min(1, -R[2, 0])))),
                            jit=float(np.sqrt(((r.target - last[0]) ** 2).mean())), slip=feet.slip, falls=r.falls, ms=r.ms, scan_ms=r.scan_ms); last[0] = r.target.copy()
        if w is None: w = csv.writer(open(O / f"{G.scene}.csv", "w")); w.writerow(row)
        w.writerow([round(float(v), 4) if k != "phase" else v for k, v in row.items()]); rows.append(row)
        if film:
            if G.scene == "debris": film.look(r.pos + [1.5, -1.55, .75], r.pos + [-.2, 0, -.1])
            else: film.look(r.pos + [-1.9, -2.0, .75], r.pos + [.2, 0, -.05])
            film.tick([NAME, f"명령 vx {want[0]:.2f}  vy {want[1]:.2f}  wz {want[2]:.2f}   ({phase})", f"실제 vx {r.v[0]:.2f}  vy {r.v[1]:.2f}  wz {r.w[2]:.2f}   시뮬 {t:.1f} 초" + (f"   넘어짐 {r.falls}번" if r.falls else "")], "넘어짐!" if t - fall[0] < 2 else note)
        if r.falls > n0: fall[0] = t
        return row
    fall = [-9.0]
    if G.scene == "debris":
        for i, y in enumerate(LANES):
            r.put(X0, y, math.pi); r.cmd[:] = 0; feet.old = None; r.falls0 = r.falls; a = world.current_time
            for _ in range(50): step(ST, f"준비 {i+1}")
            b = world.current_time; n = r.falls; ok = False; best = r.pos[0]; tb = b
            while world.current_time - b < LIMIT:
                e = math.atan2(math.sin(r.yaw - math.pi), math.cos(r.yaw - math.pi)); step((.5, 0, float(np.clip(-1.5 * e + .8 * (r.pos[1] - y), -.5, .5))), f"잔해 {i+1}번째")
                if r.pos[0] < X1: ok = True; break
            trials.append({"자리y": y, "통과": ok, "초": round(world.current_time - b, 1), "넘어짐": r.falls - n, "끝x": round(float(r.pos[0]), 2)}); print("TRIAL", trials[-1], flush=True)
    else:
        for d, c, n in SEQ[G.scene]:
            for _ in range(round(d * 50)): step(c, n)
    wall = time.time() - t0; names = list(dict.fromkeys(x["phase"] for x in rows)); res = {"policy": G.policy, "scene": G.scene, "grip": G.grip, "녹화중RTF": round((world.current_time - s0) / wall, 2), "넘어짐": r.falls, "시도": trials, "구간": {n: stats([x for x in rows if x["phase"] == n], 0 if n.startswith(("정지", "출발")) else 1.0) for n in names}}
    if film: film.close()
    (O / f"{G.scene}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=lambda v: v.item()))
    for n, v in res["구간"].items(): print(f"{n:12s} 명령 {v['명령']} 실제 {v['실제']} 넘어짐 {v['넘어짐']} 높이 {v['몸높이']} roll {v['roll최대']} pitch {v['pitch최대']} 떨림 {v['떨림']} 미끄 {v['미끄러짐']} 정책 {v['정책ms']} ms (광선 {v['높이광선ms']})", flush=True)
    print("GAIT DONE", G.policy, G.scene, "RTF", res["녹화중RTF"], "넘어짐", r.falls, flush=True)


try: main()
except Exception:
    import traceback; traceback.print_exc()
finally: S.app.close()
