#!/usr/bin/env python3
"""학습 env.yaml 두 개와 브리지 물리 설정을 한 줄씩 대조한 표 (GPU 안 씀).

  python3 isaacpjt/scripts/check/physx_compare.py --ares ~/ares_train/<run>/params/env.yaml
      [--bridge ~/ares_logs/bridge_fix/physx_d.json]   # 측정 때 --physx-report 로 남긴 실제 값 (없으면 USD + 코드에서 읽음)
      [--out ~/ares_logs/bridge_fix/PHYSX_COMPARE.md]
--bridge 가 없으면: 로봇 USD 를 pxr 로 열고, 장면은 Isaac Sim 5.1 PhysicsContext (CPU, set_defaults) 가 쓰는 값을 넣어 읽는다.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PJT = os.path.abspath(os.path.join(HERE, "..", ".."))
USD = os.path.join(PJT, "assets", "go2", "go2_from_urdf.usd")


def usd_only(out):
    """Isaac python (pxr 만) 안에서: 브리지가 만드는 것과 같은 stage 를 메모리에 만들어 usd_report."""
    sys.path.insert(0, os.path.dirname(HERE))
    import physx_match as pm
    from pxr import PhysxSchema, Usd, UsdPhysics
    st = Usd.Stage.CreateInMemory()
    st.DefinePrim("/World/Go2").GetReferences().AddReference(USD)
    sc = UsdPhysics.Scene.Define(st, "/physicsScene")
    sc.CreateGravityDirectionAttr().Set((0, 0, -1))
    sc.CreateGravityMagnitudeAttr().Set(9.81)
    a = PhysxSchema.PhysxSceneAPI.Apply(sc.GetPrim())      # physics_context.py __init__ (device cpu) 순서대로
    a.CreateBroadphaseTypeAttr().Set("MBP")
    a.CreateEnableGPUDynamicsAttr().Set(False)
    a.CreateEnableStabilizationAttr().Set(False)
    a.CreateEnableCCDAttr().Set(True)
    a.CreateSolverTypeAttr().Set("TGS")
    a.CreateTimeStepsPerSecondAttr().Set(200)
    for p in st.Traverse():                                # 브리지 main(): 드라이브 종류를 force 로
        if p.IsA(UsdPhysics.RevoluteJoint):
            UsdPhysics.DriveAPI.Get(p, "angular").CreateTypeAttr("force")
    rep = pm.usd_report(st, "/World/Go2", "/physicsScene")
    rep.update(physics_device="cpu", physics_dt=0.005, runtime={}, carb={})
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(rep, fh)


def isaac_python(*args):
    s = os.environ.get("ISAACSIM_DIR", os.path.expanduser("~/isaacsim"))
    import glob
    libs = glob.glob(f"{s}/extscache/omni.usd.libs-*")[0]
    px = glob.glob(f"{s}/extscache/omni.usd.schema.physx-*")[0]
    env = dict(os.environ, PYTHONPATH=f"{libs}:{px}", LD_LIBRARY_PATH=f"{libs}/bin:{px}/bin",
               PXR_PLUGINPATH_NAME=":".join(glob.glob(f"{px}/plugins/*/resources")))
    subprocess.run([f"{s}/kit/python/bin/python3", *args], env=env, check=True, stderr=subprocess.DEVNULL)


def load_yaml(path):
    import yaml

    class L(yaml.SafeLoader):
        pass
    L.add_multi_constructor("tag:yaml.org,2002:python/", lambda ld, suf, node: ld.construct_sequence(node)
                            if isinstance(node, yaml.SequenceNode) else None)
    with open(os.path.expanduser(path), encoding="utf-8") as fh:
        return yaml.load(fh, L)


def same(a, b):
    try:
        x, y = float(a), float(b)
        return x == y or (math.isfinite(x) and math.isfinite(y) and abs(x - y) < 1e-4 * max(1.0, abs(x)))
    except (TypeError, ValueError):
        return str(a).lower() == str(b).lower()


def fmt(v):
    try:
        f = float(v)
        return str(v) if isinstance(v, bool) or not math.isfinite(f) else f"{f:g}"
    except (TypeError, ValueError):
        return str(v)


def build(rough, ares, br, live):
    rows = []
    cfg = (rough, ares)

    def add(sec, name, train, bridge, src, e="", ok=None, note=""):
        t = [train(c) for c in cfg]
        eq = ok if ok is not None else all(same(x, bridge) for x in t)
        rows.append((sec, name, fmt(t[0]), fmt(t[1]), fmt(bridge), src, "같음" if eq else "확인 필요" if bridge == "실행 때 읽음" else "**다름**", e if not eq else "", note))
    phys = lambda k: (lambda c: c["sim"]["physics"][k])                                    # noqa: E731
    S = lambda k: br["scene"][k]                                                           # noqa: E731
    src = lambda auth: "설정함" if auth else "USD 에 없음 → PhysX 기본값"                    # noqa: E731
    add("장면", "physics dt [s]", lambda c: c["sim"]["dt"], br["physics_dt"], "World(physics_dt)")
    add("장면", "중력 z", lambda c: c["sim"]["gravity"][2], -br["gravity"][1], "PhysicsContext")
    add("장면", "솔버", lambda c: {1: "TGS", 0: "PGS"}[c["sim"]["physics"]["solver_type"]], S("solverType")[0], "PhysicsContext")
    for k, u, e in (("enable_stabilization", "enableStabilization", ""), ("enable_ccd", "enableCCD", "ccd"),
                    ("enable_external_forces_every_iteration", "enableExternalForcesEveryIteration", "ext_forces"),
                    ("bounce_threshold_velocity", "bounceThreshold", "bounce"),
                    ("friction_offset_threshold", "frictionOffsetThreshold", ""),
                    ("friction_correlation_distance", "frictionCorrelationDistance", ""),
                    ("enable_enhanced_determinism", "enableEnhancedDeterminism", ""),
                    ("min_position_iteration_count", "minPositionIterationCount", ""),
                    ("max_position_iteration_count", "maxPositionIterationCount", ""),
                    ("min_velocity_iteration_count", "minVelocityIterationCount", ""),
                    ("max_velocity_iteration_count", "maxVelocityIterationCount", "")):
        add("장면", k, phys(k), S(u)[0], src(S(u)[1]), e)
    gpu = br["physics_device"] != "cpu"
    add("장면", "물리 장치 (GPU 파이프라인)", lambda c: c["sim"]["device"].split(":")[0], "cuda" if gpu else "cpu", "World 기본",
        "안 맞춤", note="Isaac Lab 을 CPU 로 돌려도 std 0.031 · 높이 0.309 (A_cpu) 라 원인이 아님")
    add("장면", "broadphase", lambda c: "GPU", S("broadphaseType")[0], "PhysicsContext", "안 맞춤", note="장치를 따라감")
    add("장면", "원기둥 전용 충돌 (cylinderCustomGeometry)", lambda c: False,
        br["carb"].get("/physics/collisionCylinderCustomGeometry", "실행 때 읽음"), "carb 설정", "cylinder",
        note="학습 값은 Isaac Lab physx_manager.py 가 끔")
    rig = lambda k: (lambda c: c["scene"]["robot"]["spawn"]["rigid_props"][k])             # noqa: E731
    for k, u, e, conv in (("linear_damping", "linearDamping", "damping", 1), ("angular_damping", "angularDamping", "damping", 1),
                          ("max_depenetration_velocity", "maxDepenetrationVelocity", "depenetration", 1),
                          ("max_linear_velocity", "maxLinearVelocity", "max_velocity", 1),
                          ("max_angular_velocity", "maxAngularVelocity", "max_velocity", 1),
                          ("retain_accelerations", "retainAccelerations", "", 1), ("disable_gravity", "disableGravity", "", 1)):
        b = br["body"][u]
        add("링크", k, rig(k), ", ".join(b["values"]) if len(b["values"]) > 1 else b["values"][0], src(b["authored"]), e)
    b = br["body"]["enableGyroscopicForces"]
    add("링크", "enable_gyroscopic_forces", lambda c: "True" if rig("enable_gyroscopic_forces")(c) is None else rig(
        "enable_gyroscopic_forces")(c), b["values"][0], src(b["authored"]), note="학습 null = 기본값 True")
    art = lambda k: (lambda c: c["scene"]["robot"]["spawn"]["articulation_props"][k])       # noqa: E731
    A = br["articulation"]
    for k, u, e in (("enabled_self_collisions", "enabledSelfCollisions", ""),
                    ("solver_position_iteration_count", "solverPositionIterationCount", "solver"),
                    ("solver_velocity_iteration_count", "solverVelocityIterationCount", "solver")):
        add("articulation", k, art(k), A[u][0], "로봇 USD" if A[u][1] else src(False), e)
    for k in ("sleepThreshold", "stabilizationThreshold"):
        add("articulation", k, lambda c, k=k: {"sleepThreshold": 5e-5, "stabilizationThreshold": 1e-5}[k], A[k][0], src(A[k][1]),
            note="학습 null = 기본값")
    act = lambda k: (lambda c: c["scene"]["robot"]["actuators"]["base_legs"][k])            # noqa: E731
    rt = br["runtime"]
    J = br["joints"]
    first = next(iter(J.values()))
    for k, u in (("armature", "armature"), ("friction", "jointFriction")):
        live_v = rt.get(k)
        val = max(abs(v) for v in live_v) if isinstance(live_v, list) else first[u][0]
        add("관절", k, act(k), val, "PhysX 에서 읽음" if isinstance(live_v, list) else src(first[u][1]))
    for part, n in (("hip · thigh", "FL_hip_joint"), ("calf", "FL_calf_joint")):
        add("관절", f"PhysX 최대 각속도 {part} [rad/s]", lambda c, n=n: {"FL_hip_joint": 30.1, "FL_calf_joint": 15.7}[n],
            round(math.radians(float(J[n]["maxJointVelocity"][0])), 2), "로봇 USD", note="학습 null = 학습 USD 값")
    from_core = __import__("go2_multi_core")
    add("액추에이터", "kp / kd", lambda c: f"{act('stiffness')(c):g} / {act('damping')(c):g}",
        f"{from_core.TRAIN_STIFFNESS:g} / {from_core.TRAIN_DAMPING:g}", "브리지 코드")
    for part, pat in (("hip", ".*_hip_joint"), ("calf", ".*_calf_joint")):
        for k, tab in (("actuator_effort_limit", from_core.TRAIN_EFFORT_LIMIT), ("saturation_effort", from_core.TRAIN_SATURATION_EFFORT),
                       ("actuator_velocity_limit", from_core.TRAIN_VELOCITY_LIMIT)):
            add("액추에이터", f"{k} ({part})", lambda c, k=k, pat=pat: act(k)(c)[pat], tab[part], "(d) dcmotor 에서")
    dc = br.get("actuator") == "dcmotor"
    add("액추에이터", "방식", lambda c: "DCMotor (명시적)", "DCMotor (명시적)" if dc else "PhysX 드라이브 PD, 힘 상한 35", "--actuator", "(d) 에서 맞춤")
    add("로봇 모델", "링크 수", lambda c: 19, br["links"], "로봇 USD", "asset", note="학습 = Isaac 6.1 IsaacLab go2.usd 를 직접 읽은 값")
    usd_m = sum(v or 0 for v in br["usd_mass"].values())
    add("로봇 모델", "USD 질량 합 [kg]", lambda c: 15.019, round(usd_m, 3), "로봇 USD", "asset",
        note="차이 1.068 kg = 로터 12 개" if usd_m > 15.5 else "")
    zero = [n for n, v in br["usd_mass"].items() if not v]
    add("로봇 모델", "질량이 0 으로 적힌 링크", lambda c: 0, len(zero), "로봇 USD", "asset",
        note="PhysX 가 임의로 채움: " + ", ".join(zero) if zero else "")
    if "total_mass" in rt:
        add("로봇 모델", "PhysX 실제 총 질량 [kg]", lambda c: 15.019, rt["total_mass"], "PhysX 에서 읽음", "asset")
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rough", default=os.path.join(PJT, "policies", "go2", "rough", "env.yaml"))
    ap.add_argument("--ares", required=False)
    ap.add_argument("--bridge", default="")
    ap.add_argument("--out", default="~/ares_logs/bridge_fix/PHYSX_COMPARE.md")
    ap.add_argument("--usd-only", default="", help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.usd_only:
        return usd_only(args.usd_only)
    out = os.path.expanduser(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    bridge = os.path.expanduser(args.bridge)
    if not bridge:
        bridge = os.path.join(os.path.dirname(out), "physx_usd_only.json")
        isaac_python(os.path.abspath(__file__), "--usd-only", bridge)
    with open(bridge, encoding="utf-8") as fh:
        br = json.load(fh)
    sys.path.insert(0, os.path.dirname(HERE))
    rows = build(load_yaml(args.rough), load_yaml(args.ares), br, bool(args.bridge))
    L = ["# 물리 설정 대조: 학습 env.yaml vs 브리지", "",
         f"만든 시각 {time.strftime('%Y-%m-%d %H:%M')}. 브리지 값: " + (f"실행 중 실제 값 (`{os.path.basename(bridge)}`, (e) 적용 {br.get('match')})"
         if args.bridge else "GPU 없이 읽은 값 (로봇 USD + Isaac Sim 5.1 PhysicsContext 코드). 측정 때 실제 값으로 다시 확인"), "",
         "| 구분 | 항목 | 학습 rough | 학습 ares_v1 | 브리지 | 브리지 값의 출처 | 비교 | (e) 항목 | 비고 |", "|---|---|---|---|---|---|---|---|---|"]
    L += ["| " + " | ".join(r) + " |" for r in rows]
    nd = sum("다름" in r[6] for r in rows)
    L += ["", f"다른 항목 {nd} / {len(rows)} 개."]
    with open(out, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L) + "\n")
    print("\n".join(L) + f"\n→ {out}")


if __name__ == "__main__":
    sys.exit(main())
