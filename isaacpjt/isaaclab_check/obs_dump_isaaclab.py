"""관측값 맞대기 A: Isaac Lab 공식 Go2 rough Play 환경에서 HF 정책 관측 235 · 몸 높이 · 관절각을 저장한다.

같은 조건: 평지 (학습 지형 생성기에 MeshPlane 만), 명령 0, 로봇 1 대, 관측 잡음 · 질량 · 무게중심 · 밀기 · 리셋 무작위 끔
(play_policy_isaaclab.configure 그대로). 마찰은 학습 값 (로봇 0.8/0.6 × 지형 1.0 multiply), DCMotor, PhysX.
--at 시각 (기본 2 s) 에 정책에 들어간 관측 · 행동을 저장하고 --until (기본 10 s) 까지 몸 높이 · 관절각 시계열을 모은다.
결과 JSON 형식은 브리지 --obs-dump 와 같다 (compare_obs.py 로 비교).

실행: isaacpjt/isaaclab_check/run_obs_dump_isaaclab.sh [--out ~/ares_logs/obs_check/A.json]
"""

import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def main():
    argv = sys.argv[1:]
    out = os.path.expanduser("~/ares_logs/obs_check/A.json")
    at, until = 2.0, 10.0
    rest = []
    i = 0
    while i < len(argv):
        if argv[i] in ("--out", "--at", "--until"):
            val = argv[i + 1]
            if argv[i] == "--out":
                out = os.path.expanduser(val)
            elif argv[i] == "--at":
                at = float(val)
            else:
                until = float(val)
            i += 2
        else:
            rest.append(argv[i])
            i += 1
    import play_policy_isaaclab as P

    args, hydra_args = P.parse_args(rest + ["--terrain", "flat", "--num_envs", "1",
                                            "--policy", os.path.expanduser("~/hf_policy/policy.pt")])
    import torch

    from isaaclab_tasks.utils import resolve_task_config

    sys.argv = [sys.argv[0]] + hydra_args
    env_cfg, _ = resolve_task_config(P.TASK, "", play_mode=True)
    P.configure(env_cfg, args)
    env_cfg.events.reset_base.params["pose_range"] = {}        # yaw 0 (브리지와 같은 방향)
    phys = type(env_cfg.sim.physics).__name__
    assert "physx" in phys.lower(), phys
    if args.device is None:
        args.device = env_cfg.sim.device
    os.makedirs(os.path.dirname(out), exist_ok=True)

    from isaaclab.app import launch_simulation

    with launch_simulation(env_cfg, args):
        import gymnasium as gym

        import isaaclab_tasks  # noqa: F401

        env = gym.make(P.TASK, cfg=env_cfg)
        u = env.unwrapped
        om = u.observation_manager
        terms = list(om.active_terms["policy"])
        dims = [int(d[0]) if len(d) == 1 else int(d[0] * d[1]) for d in om.group_obs_term_dim["policy"]]
        print(f"[ObsA] 관측 {sum(dims)}: " + ", ".join(f"{n}({d})" for n, d in zip(terms, dims)), flush=True)
        ci = terms.index("velocity_commands")
        c0 = sum(dims[:ci])
        policy = torch.jit.load(args.policy, map_location=u.device).eval()
        cmd_term = u.command_manager.get_term("base_velocity")
        robot = u.scene["robot"]
        names = list(robot.joint_names)
        default = P.T(robot.data.default_joint_pos)[0].cpu().tolist()
        try:
            import warp as wp

            mat = wp.to_torch(robot.root_view.get_material_properties())
        except Exception as exc:  # noqa: BLE001  (기록용, 없어도 진행)
            print(f"[ObsA] 재질 읽기 실패: {exc}", flush=True)
            mat = None
        dt = u.step_dt
        series, snap = [], None
        t0 = time.time()
        with torch.inference_mode():
            obs, _ = env.reset()
            k = 0
            while True:
                cmd_term.vel_command_b[:] = 0.0
                o = obs["policy"].clone()
                o[:, c0:c0 + 3] = 0.0
                act = policy(o)
                t = k * dt
                z = float(P.T(robot.data.root_pos_w)[0, 2])
                q = P.T(robot.data.joint_pos)[0].cpu().tolist()
                series.append([round(t, 3), z] + q)
                if snap is None and t >= at - 1e-6:
                    snap = {"t": t, "obs": o[0].cpu().tolist(), "action": act[0].cpu().tolist(),
                            "base_height": z, "joint_pos": q, "joint_names": names, "default_pos": default}
                    print(f"[ObsA] t={t:.2f}s 관측 저장 (몸 높이 {z:.3f} m)", flush=True)
                if t >= until - 1e-6:
                    break
                obs, _r, term, _tr, _e = env.step(act)
                if bool(term[0]):
                    print(f"[ObsA] 넘어짐 t={t:.2f}", flush=True)
                k += 1
        res = dict(snap)
        res.update({"source": "isaaclab", "asset": "isaaclab_go2_usd", "actuator": "dcmotor",
                    "friction": "train 0.8/0.6 x terrain 1.0 multiply", "physics": phys, "obs_terms": terms,
                    "obs_dims": dims, "step_dt": dt, "series_cols": ["t", "base_height"] + names, "series": series,
                    "robot_material_env0": mat[0, :3].cpu().tolist() if mat is not None else None})
        with open(out, "w", encoding="utf-8") as fh:
            json.dump(res, fh)
        print(f"[ObsA] 저장 {out} ({time.time() - t0:.0f}s)", flush=True)
        env.close()
    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code or 0)
