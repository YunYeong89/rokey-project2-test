"""[대안] 병원 씬 Spot 1 대 + ROS 2 (웹 · 경로 계획 · 추종과 연결). Go2 브리지와 같은 토픽 규약.

spot_hospital_walk.py (Isaac Sim 5.1 예제 spot_standalone.py 복사본) 에서 고정 명령 대신 ROS 를 붙였다.
  sub /<ns>/cmd_vel (geometry_msgs/Twist, 시뮬레이션 시간 0.5 s 넘게 없으면 0)
  pub /clock (50 Hz), /<ns>/odom (nav_msgs/Odometry, 50 Hz), TF <ns>/odom → <ns>/base_link
  odom 은 지도 (map) 좌표 그대로 (multi_robot_demo.launch.py 의 map → <ns>/odom 은 항등)
정책 · 로봇 · 물리 (500 Hz) 는 원본 예제 그대로 (SpotFlatTerrainPolicy, 평지 정책: 장애물 인식 없음).

실행 (ROS 환경은 run_bridge.sh 가 맞춘다, ROS_DOMAIN_ID 102):
  ARES_BRIDGE_SCRIPT=$PWD/isaacpjt/scripts/fallback/spot_ros_bridge.py ARES_ROS_DOMAIN_ID=102 \\
      isaacpjt/scripts/run_bridge.sh [--headless] [--no-fire] [--spawn x,y,yaw_deg] [--clear-debris all|spawn|none]
"""

import argparse
import math
import os
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--no-fire", action="store_true", help="불 · 연기 (NVIDIA Flow) 끄기")
parser.add_argument("--ns", default="scout", help="ROS namespace (웹 로봇 id)")
parser.add_argument("--spawn", default="3.4,1.25,176", help="시작 x,y,방향[deg] (기본: 로비, 팀원 병원 스크립트와 같은 곳)")
parser.add_argument("--clear-debris", choices=("all", "spawn", "none"), default="all",
                    help="all (기본): 무너진 잔해 · 넘어진 소품 · 콘크리트 덩어리 제거 (Go2 웹 데모와 같음, 바닥 잔해 · 불은 남김)."
                         " spawn: 시작 1.55 m 안만. none: 그대로")
parser.add_argument("--cmd-timeout", type=float, default=0.5)
args, _unknown = parser.parse_known_args()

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
from pxr import UsdGeom

enable_extension("isaacsim.ros2.bridge")     # Isaac 내부 Jazzy rclpy (Go2 브리지와 같은 방법)
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

SCRIPT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SCRIPT_DIR))
from go2_bridge_core import CmdVelHolder  # noqa: E402

ISAACPJT_DIR = SCRIPT_DIR.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
sx, sy, syaw_deg = (float(v) for v in args.spawn.split(","))
SPAWN_YAW = math.radians(syaw_deg)
NS = args.ns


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


def clear_debris(stage, mode):
    """Go2 브리지 (clear_spawn_debris) 와 같은 기준: Collapse · OverturnedProps (+ all 이면 Chunks)."""
    if mode == "none":
        return []
    xc = UsdGeom.XformCache()
    out = []
    for prim in stage.Traverse():
        p = str(prim.GetPath())
        groups = ("Collapse", "OverturnedProps") + (("Chunks",) if mode == "all" else ())
        if prim.GetParent() and prim.GetParent().GetName() in groups and p.startswith("/World/Disaster/"):
            t = xc.GetLocalToWorldTransform(prim).ExtractTranslation()
            if mode == "all" or math.hypot(float(t[0]) - sx, float(t[1]) - sy) < 1.55:
                out.append(prim.GetPath())
    for rp in out:
        stage.RemovePrim(rp)
    return [str(p) for p in out]


def sim_stamp(t):
    sec = int(math.floor(t))
    return sec, int(round((t - sec) * 1e9)) % 1_000_000_000


first_step = True
reset_needed = False
base_command = np.zeros(3)


def on_physics_step(step_size) -> None:
    global first_step, reset_needed
    if first_step:
        spot.initialize()
        first_step = False
    elif reset_needed:
        my_world.reset(True)
        reset_needed = False
        first_step = True
    else:
        spot.forward(step_size, base_command)


if args.no_fire:
    carb.settings.get_settings().set("/rtx/flow/enabled", False)
else:
    enable_extension("omni.flowusd")
    simulation_app.update()
    apply_rtx_disaster_settings()
omni.usd.get_context().open_stage(HOSPITAL_USD)
for _ in range(5):
    simulation_app.update()
if not args.no_fire:
    apply_rtx_disaster_settings()
stage = omni.usd.get_context().get_stage()
removed = clear_debris(stage, args.clear_debris)
print(f"[Spot] 잔해 제거 ({args.clear_debris}) {len(removed)} 개", flush=True)

my_world = World(stage_units_in_meters=1.0, physics_dt=1 / 500, rendering_dt=1 / 50)
half = SPAWN_YAW / 2.0
spot = SpotFlatTerrainPolicy(prim_path="/World/Spot", name="Spot", position=np.array([sx, sy, 0.8]),
                             orientation=np.array([math.cos(half), 0.0, 0.0, math.sin(half)]))
my_world.reset()
my_world.add_physics_callback("physics_step", callback_fn=on_physics_step)

# ROS
rclpy.init()
node = rclpy.create_node("spot_bridge")
executor = SingleThreadedExecutor()
executor.add_node(node)
holder = CmdVelHolder(timeout=args.cmd_timeout)
sim_t = {"t": 0.0}
node.create_subscription(Twist, f"/{NS}/cmd_vel",
                         lambda m: holder.on_cmd(sim_t["t"], m.linear.x, m.linear.y, m.angular.z), 10)
odom_pub = node.create_publisher(Odometry, f"/{NS}/odom", 10)
clock_pub = node.create_publisher(Clock, "/clock", 10)
tf_b = TransformBroadcaster(node)
odom_frame, base_frame = f"{NS}/odom", f"{NS}/base_link"
print(f"[Spot] ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID')} sub /{NS}/cmd_vel  pub /clock /{NS}/odom  "
      f"TF {odom_frame} → {base_frame}  시작 ({sx}, {sy}) {syaw_deg:.0f}°", flush=True)

cam_eye = cam_tgt = None
next_log, wall0, falls, fallen = 0.0, None, 0, False
try:
    while simulation_app.is_running():
        my_world.step(render=True)
        if my_world.is_stopped():
            reset_needed = True
        if not my_world.is_playing():
            executor.spin_once(timeout_sec=0)
            continue
        if wall0 is None:
            wall0 = time.monotonic()
        t = my_world.current_time
        sim_t["t"] = t
        for _ in range(3):
            executor.spin_once(timeout_sec=0)
        base_command = np.array(holder.get(t), dtype=np.float64)

        pos, quat = spot.robot.get_world_pose()
        w, x, y, z = (float(v) for v in quat)
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        lin_b = R.T @ np.array(spot.robot.get_linear_velocity(), dtype=float)
        ang_b = R.T @ np.array(spot.robot.get_angular_velocity(), dtype=float)

        sec, nsec = sim_stamp(t)
        c = Clock()
        c.clock.sec, c.clock.nanosec = sec, nsec
        clock_pub.publish(c)
        od = Odometry()
        od.header.stamp = c.clock
        od.header.frame_id, od.child_frame_id = odom_frame, base_frame
        p = od.pose.pose
        p.position.x, p.position.y, p.position.z = float(pos[0]), float(pos[1]), float(pos[2])
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = x, y, z, w
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = (float(v) for v in lin_b)
        od.twist.twist.angular.x, od.twist.twist.angular.y, od.twist.twist.angular.z = (float(v) for v in ang_b)
        odom_pub.publish(od)
        tf = TransformStamped()
        tf.header.stamp = c.clock
        tf.header.frame_id, tf.child_frame_id = odom_frame, base_frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (float(v) for v in pos)
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = x, y, z, w
        tf_b.sendTransform(tf)

        down = abs(roll) > math.radians(60) or abs(pitch) > math.radians(60)
        if down and not fallen:
            falls += 1
            print(f"[Spot] 넘어짐 #{falls} t={t:.1f}s pos=({pos[0]:.2f}, {pos[1]:.2f})", flush=True)
        fallen = down

        if t >= next_log:
            rtf = t / max(time.monotonic() - wall0, 1e-6)
            print(f"[Spot] t={t:6.1f}s pos=({pos[0]:6.2f}, {pos[1]:5.2f}) z {pos[2]:.2f} yaw {math.degrees(yaw):+6.1f}° "
                  f"cmd=({base_command[0]:.2f}, {base_command[1]:.2f}, {base_command[2]:.2f}) "
                  f"rx={holder.count} 넘어짐={falls} RTF {rtf:.2f}", flush=True)
            next_log += 10.0

        if not args.headless:
            fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
            eye = np.array([pos[0], pos[1], pos[2]]) - 2.4 * fwd + np.array([0.0, 0.0, 1.3])
            tgt = np.array([pos[0], pos[1], pos[2]]) + 0.8 * fwd
            cam_eye = eye if cam_eye is None else cam_eye + 0.12 * (eye - cam_eye)
            cam_tgt = tgt if cam_tgt is None else cam_tgt + 0.12 * (tgt - cam_tgt)
            set_camera_view(eye=cam_eye, target=cam_tgt)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
    simulation_app.close()
