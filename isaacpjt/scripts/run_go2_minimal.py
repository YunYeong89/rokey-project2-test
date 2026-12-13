"""순정 최소 구성: 병원 맵 + Unitree Go2 + RL 걷기 정책(rough_2026).

필수 요소만 남긴 standalone 스크립트:
  1. 병원 USD 맵 로드 (hospital_fire_disaster.usd)
  2. 4족보행 로봇 Go2 스폰 (go2_from_urdf.usd)
  3. RL 걷기 정책 추론 (rough_2026/policy.pt, 200Hz 물리 / 50Hz 제어)

실행 예:
  ~/isaacsim/python.sh isaacpjt/scripts/run_go2_minimal.py                 # 제자리 정지 (cmd=0)
  ~/isaacsim/python.sh isaacpjt/scripts/run_go2_minimal.py --vx 0.5        # 앞으로 0.5 m/s 보행
  ~/isaacsim/python.sh isaacpjt/scripts/run_go2_minimal.py --headless      # 창 없이 실행
"""

import argparse
import math
from pathlib import Path

from isaacsim import SimulationApp


def parse_args():
    ap = argparse.ArgumentParser(description="Minimal Go2 + Hospital Map + Walking RL Policy")
    ap.add_argument("--vx", type=float, default=0.0, help="전진 속도 명령 [m/s] (기본 0.0)")
    ap.add_argument("--vy", type=float, default=0.0, help="측면 속도 명령 [m/s] (기본 0.0)")
    ap.add_argument("--wz", type=float, default=0.0, help="회전 속도 명령 [rad/s] (기본 0.0)")
    ap.add_argument("--spawn", default="-4.8,4.0,0.0", help="시작 위치 x,y,yaw(rad) (기본 -4.8,4.0,0.0)")
    ap.add_argument("--policy", default="", help="정책 TorchScript 경로 (기본 rough_2026/policy.pt)")
    ap.add_argument("--headless", action="store_true", help="GUI 창 없이 실행")
    return ap.parse_args()


ARGS = parse_args()
simulation_app = SimulationApp({"headless": ARGS.headless})

import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import UsdGeom, UsdPhysics  # noqa: E402

import sys  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
import friction_utils  # noqa: E402
from go2_multi_core import StandStillGate  # noqa: E402

# ---------------------------------------------------------------------------
# 경로 및 로봇/정책 상수
# ---------------------------------------------------------------------------
ISAACPJT_DIR = Path(__file__).resolve().parent.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
GO2_USD = str(ISAACPJT_DIR / "assets" / "go2" / "go2_from_urdf.usd")
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough_2026" / "policy.pt"

POLICY_JOINT_ORDER = [
    "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
    "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
    "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
]
DEFAULT_JOINT_POS = {
    "FL_hip_joint": 0.1, "FR_hip_joint": -0.1, "RL_hip_joint": 0.1, "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8, "FR_thigh_joint": 0.8, "RL_thigh_joint": 1.0, "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5, "FR_calf_joint": -1.5, "RL_calf_joint": -1.5, "RR_calf_joint": -1.5,
}
ACTION_SCALE = 0.25
PHYSICS_DT = 1.0 / 200.0
DECIMATION = 4  # 정책 50 Hz (200 Hz / 4)

# 정책 입력용 17x11 (187-ray) 지면 높이 스캔 그리드
SCAN_X = np.linspace(-0.8, 0.8, 17, dtype=np.float32)
SCAN_Y = np.linspace(-0.5, 0.5, 11, dtype=np.float32)


def height_scan(scene_query, pos: np.ndarray, yaw: float) -> np.ndarray:
    """로봇 주변 17x11 지면 높이 스캔 (자기 몸체 충돌체는 통과)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    scan = np.empty(len(SCAN_Y) * len(SCAN_X), dtype=np.float32)
    start_z = float(pos[2]) + 0.24
    idx = 0
    for dy in SCAN_Y:
        for dx in SCAN_X:
            wx = float(pos[0]) + cy * float(dx) - sy * float(dy)
            wy = float(pos[1]) + sy * float(dx) + cy * float(dy)
            z_cur, hit_z = start_z, 0.0
            for _ in range(3):
                hit = scene_query.raycast_closest((wx, wy, z_cur), (0.0, 0.0, -1.0), 2.5)
                if not hit["hit"]:
                    break
                if "/World/Go2" in hit.get("collision", ""):
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                hit_z = float(hit["position"][2])
                break
            scan[idx] = float(np.clip(float(pos[2]) - hit_z - 0.5, -1.0, 1.0))
            idx += 1
    return scan


def main():
    sx, sy, syaw = (float(v) for v in ARGS.spawn.split(","))
    spawn_pos = np.array([sx, sy, 0.44], dtype=np.float32)
    spawn_quat = np.array([math.cos(syaw * 0.5), 0.0, 0.0, math.sin(syaw * 0.5)], dtype=np.float32)
    cmd = np.array([ARGS.vx, ARGS.vy, ARGS.wz], dtype=np.float32)

    # 1. 병원 맵 로드 및 스폰 주변 1.55 m 잔해/박스 제거
    ctx = omni.usd.get_context()
    ctx.open_stage(HOSPITAL_USD)
    for _ in range(5):
        simulation_app.update()
    stage = ctx.get_stage()
    xf_cache = UsdGeom.XformCache()
    to_remove = []
    for prim in stage.Traverse():
        pstr = str(prim.GetPath())
        if pstr.startswith("/World/Disaster/OverturnedProps/") or pstr.startswith("/World/Disaster/Collapse/"):
            if prim.GetParent().GetName() in ("OverturnedProps", "Collapse"):
                t = xf_cache.GetLocalToWorldTransform(prim).ExtractTranslation()
                if math.hypot(float(t[0]) - sx, float(t[1]) - sy) < 1.55:
                    to_remove.append(prim.GetPath())
    for rp in to_remove:
        stage.RemovePrim(rp)

    # 2. World 생성, Go2 로봇 스폰 및 발 마찰 1.0 적용
    world = World(stage_units_in_meters=1.0, physics_dt=PHYSICS_DT, rendering_dt=PHYSICS_DT * DECIMATION)
    add_reference_to_stage(GO2_USD, "/World/Go2")
    for prim in stage.Traverse():
        if "/World/Go2" in str(prim.GetPath()) and prim.IsA(UsdPhysics.RevoluteJoint):
            drv = UsdPhysics.DriveAPI.Get(prim, "angular")
            if drv:
                drv.CreateTypeAttr("force")

    robot = SingleArticulation(prim_path="/World/Go2", name="go2", position=spawn_pos, orientation=spawn_quat)
    world.scene.add(robot)
    friction_utils.apply_train_friction(stage, "/World/Go2", static=1.0, dynamic=1.0,
                                        material_path="/World/PhysicsMaterials/friction_go2",
                                        foot_only=True)
    world.reset()

    # 관절 순서 매핑 (시뮬레이션 <-> 정책)
    dof_names = list(robot.dof_names)
    sim_to_pol = np.array([dof_names.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
    pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dof_names], dtype=np.int64)
    default_pol = np.array([DEFAULT_JOINT_POS[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
    default_sim = default_pol[pol_to_sim]

    # 3. RL 걷기 정책 로드
    policy_path = Path(ARGS.policy).expanduser() if ARGS.policy else POLICY_PATH
    policy = torch.jit.load(str(policy_path), map_location="cpu").eval()
    scene_query = omni.physx.get_physx_scene_query_interface()

    if not ARGS.headless:
        set_camera_view(eye=np.array([sx - 2.0, sy - 1.5, 1.3]), target=np.array([sx, sy, 0.35]))

    state = {"step": 0, "first": True, "last_action": np.zeros(12, dtype=np.float32)}
    stand_gate = StandStillGate()

    def reset_robot():
        ctrl = robot.get_articulation_controller()
        ctrl.set_gains(kps=np.full(12, 25.0, dtype=np.float32), kds=np.full(12, 0.5, dtype=np.float32))
        ctrl.set_max_efforts(np.full(12, 35.0, dtype=np.float32))
        robot.set_world_pose(position=spawn_pos, orientation=spawn_quat)
        robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        robot.set_joint_positions(default_sim)
        robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
        state["last_action"][:] = 0.0
        state["step"] = 0
        stand_gate.reset()

    def on_physics_step(_dt: float):
        if state["first"]:
            reset_robot()
            state["first"] = False

        if state["step"] % DECIMATION == 0:
            pos, quat = robot.get_world_pose()
            R_wb = quat_to_rot_matrix(quat)
            R_bw = R_wb.T

            lin_vel_b = (R_bw @ robot.get_linear_velocity()).astype(np.float32)
            ang_vel_b = (R_bw @ robot.get_angular_velocity()).astype(np.float32)
            proj_grav = (R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)).astype(np.float32)
            yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))

            q_pol = robot.get_joint_positions().astype(np.float32)[sim_to_pol]
            qd_pol = robot.get_joint_velocities().astype(np.float32)[sim_to_pol]
            scan = height_scan(scene_query, pos, yaw)

            obs = np.concatenate([
                lin_vel_b, ang_vel_b, proj_grav, cmd,
                q_pol - default_pol, qd_pol, state["last_action"], scan,
            ]).astype(np.float32)

            with torch.no_grad():
                action = policy(torch.from_numpy(obs).unsqueeze(0)).squeeze(0).numpy().astype(np.float32)
            action = np.clip(action, -10.0, 10.0) * stand_gate.update(cmd, lin_vel_b, ang_vel_b, PHYSICS_DT * DECIMATION)
            state["last_action"] = action

            target_sim = (default_pol + ACTION_SCALE * action)[pol_to_sim]
            robot.apply_action(ArticulationAction(joint_positions=target_sim))

        state["step"] += 1

    world.add_physics_callback("go2_minimal", on_physics_step)
    world.play()

    while simulation_app.is_running():
        world.step(render=not ARGS.headless)

    simulation_app.close()


if __name__ == "__main__":
    main()
