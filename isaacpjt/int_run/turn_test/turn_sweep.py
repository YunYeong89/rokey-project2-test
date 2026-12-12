"""nvidia Go2 rough 정책의 회전 시험 (Isaac Lab 평지, 학습 환경). 저장소 play_policy_isaaclab.py 의 설정을 그대로 쓴다.

env 를 조합별 64 대로 나눠 한 번에 돌린다. 0~2 s 정지 → 2~22 s 명령 (20 s) → 22~25 s 정지 (급정지 때 쏠림도 잰다).
좌회전 · 우회전을 반씩. 넘어짐 = 몸통 접촉 종료 (Isaac Lab) 또는 기울기 > 75.5 도 (브리지 기준). 큰 기울기 = > 40 도.
"""
import json, math, os, sys
REPO = os.path.expanduser("~/ares-bridge-test/isaacpjt/isaaclab_check"); sys.path.insert(0, REPO)
import play_policy_isaaclab as P

COMBOS = [(v, w) for v in (0.3, 0.35, 0.4) for w in (0.6, 0.8, 1.0)] + [(0.0, 0.8), (0.0, 1.0)]
COMBOS += [(0.43, 0.55), (0.3, 0.4), (0.5, 0.0)]          # 비교: 지금 skip-arc, 본 실행에서 휘청한 명령, 직진
N, T0, T1, T2 = 64, 2.0, 22.0, 25.0


def main():
    pol, out = os.path.expanduser(sys.argv[1]), os.path.expanduser(sys.argv[2])
    args, hydra = P.parse_args(["--terrain", "flat", "--num_envs", str(N * len(COMBOS)), "--headless"] if "--headless" in sys.argv
                               else ["--terrain", "flat", "--num_envs", str(N * len(COMBOS))])
    import torch
    from isaaclab_tasks.utils import resolve_task_config
    torch.manual_seed(args.seed); sys.argv = [sys.argv[0]] + hydra
    cfg, _ = resolve_task_config(P.TASK, "", play_mode=True); P.configure(cfg, args)
    tg = cfg.scene.terrain.terrain_generator; tg.num_rows = tg.num_cols = 6      # 20 s 걸어도 평지 밖으로 안 나가게
    assert "physx" in type(cfg.sim.physics).__name__.lower()
    args.device = args.device or cfg.sim.device
    from isaaclab.app import launch_simulation
    with launch_simulation(cfg, args):
        import gymnasium as gym, isaaclab_tasks  # noqa
        env = gym.make(P.TASK, cfg=cfg); u = env.unwrapped; om = u.observation_manager
        terms = list(om.active_terms["policy"]); dims = [int(math.prod(d)) for d in om.group_obs_term_dim["policy"]]
        print("[Turn] 관측", list(zip(terms, dims)), flush=True); assert sum(dims) == 235
        c0 = sum(dims[:terms.index("velocity_commands")]); dev = u.device; n = u.num_envs; dt = u.step_dt
        policy = torch.jit.load(pol, map_location=dev).eval(); ct = u.command_manager.get_term("base_velocity"); rob = u.scene["robot"]
        tgt = torch.zeros(n, 3, device=dev)
        for i, (v, w) in enumerate(COMBOS):
            tgt[i * N:(i + 1) * N, 0] = v; tgt[i * N:(i + 1) * N, 2] = w
        tgt[torch.arange(n, device=dev) % 2 == 1, 2] *= -1.0
        def setc(o, t):
            c = tgt if T0 <= t < T1 else tgt * 0; ct.vel_command_b[:] = c; o = o.clone(); o[:, c0:c0 + 3] = c; return o
        keys = ("x", "y", "z", "tilt", "vx", "vy", "wz", "term"); R = {k: [] for k in keys}
        with torch.inference_mode():
            o, _ = env.reset(); o = setc(o["policy"], 0.0)
            for k in range(int(round(T2 / dt))):
                o, _, term, _, _ = env.step(policy(o)); t = (k + 1) * dt
                g = P.T(rob.data.projected_gravity_b); p = P.T(rob.data.root_pos_w); v = P.T(rob.data.root_lin_vel_b); w = P.T(rob.data.root_ang_vel_b)
                for key, val in zip(keys, (p[:, 0], p[:, 1], p[:, 2], torch.rad2deg(torch.acos((-g[:, 2]).clamp(-1, 1))), v[:, 0], v[:, 1], w[:, 2], term.float())):
                    R[key].append(val.float().cpu().clone())
                o = setc(o["policy"], t)
                if (k + 1) % 250 == 0: print(f"[Turn] t={t:.0f}", flush=True)
        import numpy as np
        np.savez_compressed(out, combos=np.array(COMBOS), N=N, dt=dt, cmd=tgt.cpu().numpy(), **{k: torch.stack(v).numpy() for k, v in R.items()})
        print("[Turn] 저장", out, flush=True); env.close()
    return 0


if __name__ == "__main__":
    c = main(); sys.stdout.flush(); os._exit(c)
