# SPDX-FileCopyrightText: Copyright (c) 2021-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""[대안 확인용] Isaac Sim 5.1 예제 spot_standalone.py 복사본 → 병원 씬에서 Spot 1 대.

원본: ~/isaacsim/standalone_examples/api/isaacsim.robot.policy.examples/spot_standalone.py
바꾼 것:
  - 바닥 (Grid default_environment) 대신 isaacpjt/scenes/hospital_fire_disaster.usd 를 연다 (불 · 연기 켬)
  - 시작: 로비 (3.4, 1.25), 방향 176° (팀원 run_go2_hospital_disaster.py 와 같은 곳)
  - 명령: 정지 5 s → 직진 0.5 m/s 20 s → 회전 0.5 rad/s 5 s → 정지 5 s 후 끝
  - 2 s 마다 위치 · 몸 높이 (발 아래 바닥 기준) · roll/pitch 출력, 넘어짐 기록 (리셋 없이 계속)
  - 끝나면 넘어짐 횟수 · 이동 거리 · RTF 출력, 스크린샷 · 요약 JSON 을 ~/ares_logs/spot_walk/<시각>/ 에 저장
정책 · 로봇 · 물리 (500 Hz) 는 원본 그대로 (SpotFlatTerrainPolicy, 평지 정책: 높이 스캔 없음).

실행: ~/isaacsim/python.sh isaacpjt/scripts/fallback/spot_hospital_walk.py [--headless] [--no-fire]
"""

import argparse
import json
import math
import os
import time
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--test", default=False, action="store_true", help="Run in test mode")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--no-fire", action="store_true", help="불 · 연기 (NVIDIA Flow) 끄기")
parser.add_argument("--out", default="", help="결과 디렉터리 (기본 ~/ares_logs/spot_walk/<시각>)")
args, unknown = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import carb
import numpy as np
import omni.physx
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy
from isaacsim.storage.native import get_assets_root_path

ISAACPJT_DIR = Path(__file__).resolve().parent.parent.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
SPAWN_XY = (3.4, 1.25)
SPAWN_YAW = math.radians(176.0)
# (끝 시각 s, 명령 [vx, vy, wz], 이름)
SCHEDULE = [(5.0, (0.0, 0.0, 0.0), "정지"), (25.0, (0.5, 0.0, 0.0), "직진 0.5"),
            (30.0, (0.0, 0.0, 0.5), "회전 0.5"), (35.0, (0.0, 0.0, 0.0), "정지")]
SNAP_TIMES = [4.0, 12.0, 20.0, 27.0, 34.0]
OUT = Path(args.out or os.path.expanduser(f"~/ares_logs/spot_walk/{time.strftime('%Y%m%d_%H%M%S')}"))

first_step = True
reset_needed = False


def apply_rtx_disaster_settings():
    """run_go2_multi_bridge.py 와 같은 불 · 연기 · 안개 설정."""
    settings = carb.settings.get_settings()
    settings.set("/rtx/flow/enabled", True)
    settings.set("/rtx/flow/pathTracingEnabled", True)
    settings.set("/rtx/flow/rayTracedReflectionsEnabled", True)
    settings.set("/rtx/flow/rayTracedTranslucencyEnabled", True)
    settings.set("/rtx/flow/rayTracedShadowsEnabled", True)
    settings.set("/rtx/flow/maxBlocks", 8192)
    settings.set("/rtx/fog/enabled", True)
    settings.set("/rtx/fog/fogZup/enabled", True)
    settings.set_float_array("/rtx/fog/fogColor", [0.070, 0.045, 0.032])
    settings.set("/rtx/fog/fogColorIntensity", 1.25)
    settings.set("/rtx/fog/fogStartDist", 1.8)
    settings.set("/rtx/fog/fogEndDist", 16.5)
    settings.set("/rtx/fog/fogDistanceDensity", 0.78)
    settings.set("/rtx/fog/fogStartHeight", 3.4)
    settings.set("/rtx/fog/fogHeightDensity", 0.35)
    settings.set("/rtx/fog/fogHeightFalloff", 0.40)


def command_at(t):
    for t_end, cmd, name in SCHEDULE:
        if t < t_end:
            return np.array(cmd, dtype=np.float64), name
    return None, "끝"


def roll_pitch_yaw(q):
    w, x, y, z = (float(v) for v in q)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def floor_z_below(sq, x, y, z_top):
    """아래로 레이 한 번 (raycast_all): Spot (/World/Spot) 이 아닌 가장 가까운 충돌체 높이."""
    hits = []

    def report(h):
        if "/World/Spot" not in h.collision:
            hits.append((h.distance, float(h.position[2]), h.collision))
        return True

    sq.raycast_all((x, y, z_top), (0.0, 0.0, -1.0), 4.0, report)
    if not hits:
        return None, ""
    _d, z, path = min(hits)
    return z, path


# initialize robot on first step, run robot advance
def on_physics_step(step_size) -> None:
    global first_step
    global reset_needed
    if first_step:
        spot.initialize()
        first_step = False
    elif reset_needed:
        my_world.reset(True)
        reset_needed = False
        first_step = True
    else:
        spot.forward(step_size, base_command)


# 불 · 연기 (원본에는 없음): 장면을 열기 전에 Flow 확장을 켠다
if args.no_fire:
    carb.settings.get_settings().set("/rtx/flow/enabled", False)
else:
    enable_extension("omni.flowusd")
    simulation_app.update()
    apply_rtx_disaster_settings()

# spawn hospital scene (원본: Grid default_environment 를 /World/Ground 로 참조)
omni.usd.get_context().open_stage(HOSPITAL_USD)
for _ in range(5):
    simulation_app.update()
if not args.no_fire:
    apply_rtx_disaster_settings()

# spawn world
my_world = World(stage_units_in_meters=1.0, physics_dt=1 / 500, rendering_dt=1 / 50)
assets_root_path = get_assets_root_path()
if assets_root_path is None:
    carb.log_error("Could not find Isaac Sim assets folder")

# spawn robot (로비, 176°)
half = SPAWN_YAW / 2.0
spot = SpotFlatTerrainPolicy(
    prim_path="/World/Spot",
    name="Spot",
    position=np.array([SPAWN_XY[0], SPAWN_XY[1], 0.8]),
    orientation=np.array([math.cos(half), 0.0, 0.0, math.sin(half)]),
)
my_world.reset()
my_world.add_physics_callback("physics_step", callback_fn=on_physics_step)

# robot command
base_command = np.zeros(3)

sq = omni.physx.get_physx_scene_query_interface()
OUT.mkdir(parents=True, exist_ok=True)
print(f"[Spot] 병원 씬 {HOSPITAL_USD}, 시작 {SPAWN_XY} {math.degrees(SPAWN_YAW):.0f}°, 결과 {OUT}", flush=True)

falls, fallen, fall_log = 0, False, []
dist, prev_xy, start_xy = 0.0, None, None
next_print, snap_i = 0.0, 0
cam_eye = cam_tgt = None
log_rows = []
wall0 = None
t_sim = 0.0

while simulation_app.is_running():
    my_world.step(render=True)
    if my_world.is_stopped():
        reset_needed = True
    if not my_world.is_playing():
        continue
    if wall0 is None:
        wall0 = time.monotonic()
    t_sim = my_world.current_time
    cmd, phase = command_at(t_sim)
    if cmd is None:
        break
    base_command = cmd

    pos, quat = spot.robot.get_world_pose()
    roll, pitch, yaw = roll_pitch_yaw(quat)
    xy = (float(pos[0]), float(pos[1]))
    if start_xy is None:
        start_xy = xy
    if prev_xy is not None:
        dist += math.hypot(xy[0] - prev_xy[0], xy[1] - prev_xy[1])
    prev_xy = xy
    floor_z, floor_path = floor_z_below(sq, xy[0], xy[1], float(pos[2]) + 0.5)
    height = float(pos[2]) - floor_z if floor_z is not None else float("nan")

    # 넘어짐: roll/pitch > 60° 또는 몸 높이 < 0.25 m (리셋 없이 기록만)
    down = abs(roll) > math.radians(60) or abs(pitch) > math.radians(60) or (height == height and height < 0.25)
    if down and not fallen:
        falls += 1
        fall_log.append({"t": round(t_sim, 2), "pos": [round(v, 2) for v in xy], "height": round(height, 3),
                         "roll_deg": round(math.degrees(roll), 1), "pitch_deg": round(math.degrees(pitch), 1)})
        print(f"[Spot] 넘어짐 #{falls} t={t_sim:.2f}s pos=({xy[0]:.2f}, {xy[1]:.2f}) 높이 {height:.2f} "
              f"roll {math.degrees(roll):+.0f}° pitch {math.degrees(pitch):+.0f}°", flush=True)
    fallen = down if down else (fallen and height == height and height < 0.35)

    if t_sim >= next_print:
        rtf = t_sim / max(time.monotonic() - wall0, 1e-6)
        row = {"t": round(t_sim, 1), "phase": phase, "x": round(xy[0], 2), "y": round(xy[1], 2),
               "height": round(height, 3), "roll_deg": round(math.degrees(roll), 1),
               "pitch_deg": round(math.degrees(pitch), 1), "yaw_deg": round(math.degrees(yaw), 1),
               "floor": floor_path, "rtf": round(rtf, 2)}
        log_rows.append(row)
        print(f"[Spot] t={t_sim:5.1f}s {phase:7s} pos=({xy[0]:6.2f}, {xy[1]:5.2f}) 높이 {height:.3f} m "
              f"roll {math.degrees(roll):+5.1f}° pitch {math.degrees(pitch):+5.1f}° yaw {math.degrees(yaw):+6.1f}° "
              f"바닥 {floor_path.split('/')[-1] or '-'} RTF {rtf:.2f}", flush=True)
        next_print += 2.0

    # 추적 카메라 (뒤 2.2 m, 위 1.2 m, 부드럽게) + 스크린샷
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    eye = np.array([pos[0], pos[1], pos[2]]) - 2.2 * fwd + np.array([0.0, 0.0, 1.2])
    tgt = np.array([pos[0], pos[1], pos[2]]) + 0.6 * fwd
    cam_eye = eye if cam_eye is None else cam_eye + 0.15 * (eye - cam_eye)
    cam_tgt = tgt if cam_tgt is None else cam_tgt + 0.15 * (tgt - cam_tgt)
    set_camera_view(eye=cam_eye, target=cam_tgt)
    if snap_i < len(SNAP_TIMES) and t_sim >= SNAP_TIMES[snap_i]:
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        capture_viewport_to_file(get_active_viewport(), str(OUT / f"snap_{snap_i}_t{SNAP_TIMES[snap_i]:04.1f}s.png"))
        snap_i += 1

wall = time.monotonic() - wall0 if wall0 else 0.0
for _ in range(30):          # 마지막 스크린샷이 써지도록
    simulation_app.update()
pos, _q = spot.robot.get_world_pose()
summary = {"falls": falls, "fall_log": fall_log, "path_dist_m": round(dist, 3),
           "net_disp_m": round(math.hypot(float(pos[0]) - start_xy[0], float(pos[1]) - start_xy[1]), 3) if start_xy else None,
           "start": start_xy, "end": [round(float(pos[0]), 2), round(float(pos[1]), 2)],
           "sim_s": round(t_sim, 2), "wall_s": round(wall, 2), "rtf": round(t_sim / wall, 3) if wall else None,
           "fire": not args.no_fire, "headless": args.headless, "log": log_rows}
with open(OUT / "summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, indent=1, ensure_ascii=False)
print(f"[Spot] 끝: 넘어짐 {falls} 회, 이동 거리 {dist:.2f} m (시작→끝 {summary['net_disp_m']} m), "
      f"RTF {summary['rtf']} (sim {t_sim:.1f} s / 실제 {wall:.1f} s), 결과 {OUT}", flush=True)

if args.test is True:
    print("Reached: ", spot.robot.get_world_pose()[0])
simulation_app.close()
