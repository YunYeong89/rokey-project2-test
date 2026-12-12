"""HF Go2 rough 정책 (TorchScript policy.pt) 을 학습과 같은 Isaac Lab 공식 환경에서 돌려 걸음새를 잰다.

목적: 병원 씬에서 걸음이 나쁜 원인이 정책인지 실행 환경 (브리지) 인지 가른다.

- Isaac Lab 3.0.0rc1 + Isaac Sim 6.1 (정책 학습 버전), task Isaac-Velocity-Rough-UnitreeGo2, PhysX (physics=isaacsim_physx).
  공식 Go2 USD, DCMotor (base_legs), 학습 마찰 (로봇 0.8/0.6 · 지형 1.0/1.0 multiply) 그대로.
- rsl_rl runner 없이 exported/policy.pt 를 torch.jit.load 해서 관측 (N, 235) → 행동 (N, 12).
- 관측 크기 235 와 항 순서가 env.yaml 과 같은지 확인하고, 다르면 멈춘다 (exit 2).
- 고정 명령 순서 (gait_metrics.PHASES): 정지 10 s → 직진 0.5 m/s 20 s → 정지 5 s → 회전 0.5 rad/s 10 s → 명령 0 60 s.
  명령 생성기는 heading 끔 · 서 있기 env 0 · 재표본 안 함으로 바꾸고, 매 스텝 vel_command_b 를 직접 쓴다.
- 측정용으로 바꾼 것 (학습 때는 켜져 있음): 관측 노이즈, 밀기 · 질량 · 무게중심 무작위화, 리셋 속도 · 관절 무작위, 20 s time_out.
  마찰 · 모터 · 로봇 모델 · 물리 dt · decimation · 지형은 학습과 같다.

실행: isaacpjt/isaaclab_check/run_play_policy.sh --terrain flat|rough [--num_envs 4] [--video]
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from gait_metrics import TOTAL_S, GaitRecorder, phase_at, write_summary  # noqa: E402

TASK = "Isaac-Velocity-Rough-UnitreeGo2"
DEFAULT_POLICY = os.path.expanduser("~/policies/hf_go2_rough/exported/policy.pt")
DEFAULT_ENV_YAML = os.path.expanduser("~/policies/hf_go2_rough/params/env.yaml")
DEFAULT_OUT = os.path.expanduser("~/ares_logs/policy_check")
OBS_DIM = 235


def expected_obs_terms(env_yaml):
    """env.yaml 의 observations.policy 항 이름 (순서대로)."""
    import yaml

    class Loader(yaml.SafeLoader):
        pass

    Loader.add_constructor("tag:yaml.org,2002:python/tuple", lambda ld, n: tuple(ld.construct_sequence(n)))
    with open(env_yaml, encoding="utf-8") as f:
        cfg = yaml.load(f, Loader=Loader)
    pol = cfg["observations"]["policy"]
    return [k for k, v in pol.items() if isinstance(v, dict) and "func" in v]


def parse_args(argv):
    from isaaclab.app import add_launcher_args
    from isaaclab_tasks.utils import setup_preset_cli

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--terrain", choices=("flat", "rough"), default="flat",
                    help="flat: 학습 지형 생성기에 평지만 / rough: 학습 거친 지형 (play 모드 5x5, 난이도 무작위)")
    ap.add_argument("--num_envs", type=int, default=4)
    ap.add_argument("--policy", default=DEFAULT_POLICY)
    ap.add_argument("--env-yaml", default=DEFAULT_ENV_YAML)
    ap.add_argument("--out", default=DEFAULT_OUT)
    ap.add_argument("--label", default="", help="결과 이름 (기본 isaaclab_<terrain>)")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--video", action="store_true", help=f"mp4 를 --out 에 저장 (전체 {TOTAL_S:.0f} s)")
    ap.add_argument("--video_length", type=int, default=None)
    ap.add_argument("--video_interval", type=int, default=None)
    add_launcher_args(ap)
    ap.set_defaults(device=None)
    if not any(a.startswith("physics=") for a in argv):
        argv = list(argv) + ["physics=isaacsim_physx"]      # 학습과 같은 PhysX (HF README IL-X-011)
    args, hydra_args = setup_preset_cli(ap, argv)
    args.frontend = "torch"
    return args, hydra_args


def configure(env_cfg, args):
    """측정용 설정. 마찰 · 모터 · 로봇 · dt · 지형은 건드리지 않는다."""
    env_cfg.scene.num_envs = args.num_envs
    env_cfg.seed = args.seed
    env_cfg.episode_length_s = TOTAL_S + 60.0                # time_out 이 측정 중에 안 나게 (항은 남겨 둔다)
    env_cfg.observations.policy.enable_corruption = False
    ev = env_cfg.events
    for name in ("add_base_mass", "base_com", "push_robot", "base_external_force_torque"):
        if hasattr(ev, name):
            setattr(ev, name, None)
    if getattr(ev, "reset_base", None) is not None:
        ev.reset_base.params["velocity_range"] = {}
        ev.reset_base.params["pose_range"] = {"yaw": (-math.pi, math.pi)}
    if getattr(ev, "reset_robot_joints", None) is not None:
        ev.reset_robot_joints.params["position_range"] = (1.0, 1.0)
    cmd = env_cfg.commands.base_velocity
    cmd.heading_command = False
    cmd.rel_heading_envs = 0.0
    cmd.rel_standing_envs = 0.0
    cmd.resampling_time_range = (1.0e9, 1.0e9)
    cmd.debug_vis = bool(args.video)
    tg = env_cfg.scene.terrain.terrain_generator
    if args.terrain == "flat":
        # height_scan 관측 (187) 을 그대로 쓰려고 plane 대신 생성기에 평지 sub-terrain 만 둔다
        from isaaclab.terrains import MeshPlaneTerrainCfg

        tg.sub_terrains = {"flat": MeshPlaneTerrainCfg(proportion=1.0)}
        tg.num_rows, tg.num_cols = 2, 2
        tg.curriculum = False
        env_cfg.curriculum.terrain_levels = None
    return env_cfg


def T(x):
    """Isaac Lab 3 데이터 (warp 배열 래퍼) → torch."""
    return x.torch if hasattr(x, "torch") else x


def main():
    args, hydra_args = parse_args(sys.argv[1:])
    import torch

    from isaaclab_tasks.utils import resolve_task_config

    torch.manual_seed(args.seed)
    expected = expected_obs_terms(args.env_yaml)
    sys.argv = [sys.argv[0]] + hydra_args
    env_cfg, _ = resolve_task_config(TASK, "", play_mode=True)
    configure(env_cfg, args)
    phys = type(env_cfg.sim.physics).__name__
    print(f"[PlayCheck] task {TASK}, physics cfg {phys}, terrain {args.terrain}, num_envs {args.num_envs}", flush=True)
    if "physx" not in phys.lower():
        print(f"[PlayCheck] 물리가 PhysX 가 아님 ({phys}). 학습과 다르므로 멈춘다.", flush=True)
        return 2
    if args.device is None:
        args.device = env_cfg.sim.device
    label = args.label or f"isaaclab_{args.terrain}"
    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)

    from isaaclab_rl.entrypoints.common import apply_video_recording, pre_launch_video_config

    if args.video:
        args.enable_cameras = True
        pre_launch_video_config(env_cfg, args_cli=args)

    from isaaclab.app import launch_simulation

    with launch_simulation(env_cfg, args):
        import gymnasium as gym

        import isaaclab_tasks  # noqa: F401

        steps = int(round(TOTAL_S / (env_cfg.sim.dt * env_cfg.decimation)))
        if args.video:
            args.video_length = args.video_length or steps
            args.video_interval = args.video_interval or 10 * steps
            apply_video_recording(env_cfg, out, args, subdir="play")
            for rc in getattr(env_cfg, "video_recorders", []) or []:
                rc.output_dir = out
                rc.output_filename_prefix = label
                rc.video_length = args.video_length
        env = gym.make(TASK, cfg=env_cfg)
        u = env.unwrapped
        om = u.observation_manager
        terms = list(om.active_terms["policy"])
        dims = [int(math.prod(d)) for d in om.group_obs_term_dim["policy"]]
        total = int(math.prod(om.group_obs_dim["policy"]))
        print(f"[PlayCheck] 관측 {total}: " + ", ".join(f"{n}({d})" for n, d in zip(terms, dims)), flush=True)
        print(f"[PlayCheck] env.yaml 관측 순서: {expected}", flush=True)
        if total != OBS_DIM or terms != expected:
            print(f"[PlayCheck] 관측이 학습과 다르다 (크기 {total} vs {OBS_DIM}, 순서 {terms == expected}). 멈춘다.",
                  flush=True)
            env.close()
            return 2
        ci = terms.index("velocity_commands")
        c0 = sum(dims[:ci])
        assert dims[ci] == 3

        policy = torch.jit.load(args.policy, map_location=u.device).eval()
        cmd_term = u.command_manager.get_term("base_velocity")
        robot = u.scene["robot"]
        foot_ids, foot_names = robot.find_bodies(".*_foot")
        sensor = u.scene["contact_forces"]
        sfoot_ids, _ = sensor.find_bodies(".*_foot")
        dt = u.step_dt
        print(f"[PlayCheck] policy {args.policy}, step_dt {dt}, 발 {foot_names}, 스텝 {steps}", flush=True)
        recs = [GaitRecorder(f"env{i}") for i in range(u.num_envs)]

        def set_cmd(obs, t):
            c = torch.tensor(phase_at(t)[1], device=u.device, dtype=torch.float32)
            cmd_term.vel_command_b[:] = c
            obs = obs.clone()
            obs[:, c0:c0 + 3] = c
            return obs

        def record(t):
            pos = T(robot.data.root_pos_w)
            q = T(robot.data.root_quat_w)                     # (w, x, y, z)
            yaw = torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
            vb, wb = T(robot.data.root_lin_vel_b), T(robot.data.root_ang_vel_b)
            fv = T(robot.data.body_lin_vel_w)[:, foot_ids, :2].norm(dim=-1)
            ff = T(sensor.data.net_forces_w)[:, sfoot_ids].norm(dim=-1)
            p, y, v, w, fvs, ffs = (a.cpu().tolist() for a in (pos, yaw, vb, wb, fv, ff))
            for i, r in enumerate(recs):
                r.add(t, p[i][0], p[i][1], y[i], v[i][0], v[i][1], w[i][2], p[i][2])
                r.add_slip(t, fvs[i], ffs[i], dt)

        t0 = time.time()
        with torch.inference_mode():
            obs, _ = env.reset()
            obs = set_cmd(obs["policy"], 0.0)
            record(0.0)
            for k in range(steps):
                act = policy(obs)
                obs, _rew, term, _trunc, _extra = env.step(act)
                t = (k + 1) * dt
                for i in term.nonzero(as_tuple=False).flatten().tolist():
                    recs[i].fell()
                    print(f"[PlayCheck] env{i} 넘어짐 (base 접촉) t={t:.2f}", flush=True)
                record(t)
                obs = set_cmd(obs["policy"], t)
                if (k + 1) % 500 == 0:
                    print(f"[PlayCheck] t={t:.0f}s {phase_at(t)[0]} (실시간 {time.time() - t0:.0f}s)", flush=True)
        per = [r.summary() for r in recs]
        for r in recs:
            r.write_csv(os.path.join(out, f"{label}_{r.name}.csv"))
        extra = {"asset": "isaaclab_go2_usd", "actuator": "dcmotor", "friction": "train", "floor": args.terrain,
                 "physics": phys}
        mean = write_summary(os.path.join(out, f"{label}_summary.csv"), label, per, extra)
        with open(os.path.join(out, f"{label}_summary.json"), "w", encoding="utf-8") as f:
            json.dump({"label": label, **extra, "mean": mean, "robots": per}, f, indent=1)
        print(f"[Check] {label}: {json.dumps(mean, ensure_ascii=False)}", flush=True)
        env.close()
    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code or 0)
