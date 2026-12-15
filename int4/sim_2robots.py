"""test1 의 병원 시뮬레이션 (run_go2_hospital_mapping.py) 을 로봇 2대로. 원본은 고치지 않고 불러와서 장면 정리 · 정책 · 센서 설정을 그대로 쓴다.

/World/Go2_1 = robot1 (정찰: RGB + 깊이 + 360° RTX 라이다), /World/Go2_2 = robot2 (보급: 라이다만. rtx 또는 가벼운 ray)
발행  /clock  /robotN/odom (map 좌표)  /robotN/scan  /robot1/camera/{image_raw,depth/image_raw,camera_info}
TF    robotN/odom → robotN/base → robotN/lidar, robot1/FrontCamera   (map → robot1/odom 은 매퍼, map → robot2/odom 은 nav launch)
구독  /robotN/cmd_vel (0.5 s 동안 안 오면 정지)
로봇마다 걷기 정책 (--gait, 기본 rough_fast) 하나씩 (안에 기록이 있어 공유하지 않는다). torch 스레드 2개.
"""
import argparse, csv, math, os, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent; SCRIPTS = HERE.parent / "isaacpjt" / "scripts"
ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true"); ap.add_argument("--no-rgb", action="store_true"); ap.add_argument("--no-people", action="store_true")
ap.add_argument("--spawns", default="3.4,1.25,176;8.0,-1.6,180", help="robot1;robot2 의 x,y,yaw[도]")
ap.add_argument("--people", default="", help="생존자 x,y,yaw[도][,자세];... 자세: stand (기본), side (옆으로 누움), prone (엎드림). 비우면 test1 기본 3명")
ap.add_argument("--people-light", choices=("on", "off"), default="on", help="사람 위 조명: on = 지금까지와 같음 (test1 fc440aa), off = 없음 (test1 36b0a7d)")
ap.add_argument("--people-solid", choices=("on", "off"), default="on", help="사람에게 충돌 모양을 붙인다 (off = 12/13 낮까지의 상태: 광선 라이다에 안 보임)")
ap.add_argument("--lidar2", choices=("rtx", "ray"), default="rtx", help="robot2 라이다: rtx (Slamtec) 또는 ray (PhysX 360줄, 가볍다)")
ap.add_argument("--lidar1", choices=("rtx", "ray"), default="ray", help="robot1 라이다: rtx (test1 원래 값) 또는 ray (기본, 광선 720줄, 30 m, 몸 위 0.47 m 수평. 빠지는 조각이 없다)")
ap.add_argument("--fall-reset", choices=("inplace", "spawn"), default="inplace", help="넘어지면: 그 자리에서 다시 세움 / 출발점 (원본 방식)")
ap.add_argument("--state-topics", action="store_true", help="odom 오차 시험용: /robot1/joint_states, /robot1/imu (200 Hz), /robot1/ground_truth (50 Hz) 도 낸다 (기본 끔)"); ap.add_argument("--cam-fov", type=float, default=0.0, help="robot1 앞 카메라 가로 시야각 [도]. 0 = 원래 값 (87도)"); ap.add_argument("--head-every", type=int, default=12, help="머리 카메라: 화면 몇 장에 한 번 찍나 (50장 = 시뮬 1초)"); ap.add_argument("--head-renders", type=int, default=3, help="한 번 찍을 때 그리는 장수"); ap.add_argument("--head-res", default="320x240"); ap.add_argument("--head-cam", action="store_true", help="robot1 머리 위의 돌아가는 카메라 (RGB 320x240, 초당 4장, 기본 끔). 좌우로 훑다가 /robot1/head/look 이 오면 그쪽을 본다"); ap.add_argument("--view", default="auto", help="화면이 따라갈 로봇: robot1, robot2, both, fix:눈xyz,목표xyz, auto (robot2 가 움직이면 robot2), split (로봇마다 창 하나씩)")
ap.add_argument("--gait", default="rough_fast", choices=["rough_fast", "mixed_74k"], help="걷기 정책. rough_fast: origin/qownsdud_home_1 의 poc/policies/policy_rough_fast.pt, mixed_74k: test1 원본 정책")
ap.add_argument("--view-res", default="960x540"); ap.add_argument("--trace", default="", help="로봇 궤적 csv"); ap.add_argument("--no-cap", action="store_true", help="실시간보다 빨라도 기다리지 않음")
ap.add_argument("--slam-scan", action="store_true", help="robot1 SLAM 용 광선 라이다 /robot1/scan_ray (720줄, 10 Hz). 화면 갱신이 밀려도 빠지는 구간이 없다")
A = ap.parse_args()
sys.path[:0] = [str(HERE), str(SCRIPTS)]; sys.argv = [sys.argv[0]] + (["--headless"] if A.headless else [])
import isaacsim                                        # noqa: E402
_App = isaacsim.SimulationApp
W, H = map(int, A.view_res.split("x"))
isaacsim.SimulationApp = lambda cfg: _App({**cfg, "width": W, "height": H})
import run_go2_hospital_mapping as T1                  # noqa: E402  (여기서 Isaac 이 켜진다)
import viewport_recorder                               # noqa: E402
import numpy as np, omni.usd, omni.kit.commands, torch, omni.graph.core as og  # noqa: E401,E402
import omni.replicator.core as rep                     # noqa: E402
from pxr import Gf, UsdLux, UsdPhysics                 # noqa: E402
from isaacsim.core.api import World                    # noqa: E402
from isaacsim.core.prims import SingleArticulation     # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction      # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view     # noqa: E402

app = T1.simulation_app; REC = viewport_recorder.attach(app); torch.set_num_threads(2)
KP, KD, CMD_SCALE = 25.0, 0.5, np.array([0.5, 1, 1], np.float32)      # 원본 main() 의 mixed_74k 값 (rough_fast 도 힘 · 감쇠는 같다)
# rough_fast (Isaac Lab 순서: 엉덩이 4, 허벅지 4, 종아리 4). 입력 235 = 몸 속도 3, 회전 3, 중력 3, 명령 3, 관절 12, 관절 속도 12, 지난 동작 12, 발밑 높이 17 x 11
ROUGH = A.gait == "rough_fast"; ROUGH_PT = T1.ISAACPJT_DIR / "policies/go2/rough_fast/policy_rough_fast.pt"
JOINTS = [f"{leg}_{j}_joint" for j in ("hip", "thigh", "calf") for leg in ("FL", "FR", "RL", "RR")] if ROUGH else list(T1.MODEL_JOINT_NAMES)
REST = T1.MOE_DEFAULT_POS[[list(T1.MODEL_JOINT_NAMES).index(n) for n in JOINTS]]
GRID = np.array([(x, y) for y in np.arange(-5, 6) / 10 for x in np.arange(-8, 9) / 10])


def train_physics(stage, scene, paths):
    """rough_fast 를 학습할 때의 물리 값으로 (팀원 friction_utils · physx_match 의 foot_only, ext_forces, damping, depenetration, solver 와 같은 값). 로봇에만 쓴다"""
    from pxr import PhysxSchema, Usd, UsdShade
    PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath(scene)).CreateEnableExternalForcesEveryIterationAttr(True)
    m = UsdShade.Material.Define(stage, "/World/PhysicsMaterials/go2_foot"); f = UsdPhysics.MaterialAPI.Apply(m.GetPrim()); f.CreateStaticFrictionAttr(0.85); f.CreateDynamicFrictionAttr(0.65); f.CreateRestitutionAttr(0.0)
    PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim()).CreateFrictionCombineModeAttr("max"); feet = links = 0
    for path in paths:
        for p in list(Usd.PrimRange(stage.GetPrimAtPath(path), Usd.TraverseInstanceProxies())):
            if p.IsInstance() and "foot" in str(p.GetPath()).lower(): p.SetInstanceable(False)      # 이 실행에서만 푼다 (파일은 그대로)
        for p in Usd.PrimRange(stage.GetPrimAtPath(path)):
            if p.HasAPI(UsdPhysics.RigidBodyAPI): b = PhysxSchema.PhysxRigidBodyAPI.Apply(p); b.CreateLinearDampingAttr(0.0); b.CreateAngularDampingAttr(0.0); b.CreateMaxDepenetrationVelocityAttr(1.0); links += 1
            if p.HasAPI(UsdPhysics.ArticulationRootAPI): b = PhysxSchema.PhysxArticulationAPI.Apply(p); b.CreateSolverPositionIterationCountAttr(4); b.CreateSolverVelocityIterationCountAttr(0)
            if p.HasAPI(UsdPhysics.CollisionAPI) and "foot" in str(p.GetPath()).lower(): UsdShade.MaterialBindingAPI.Apply(p).Bind(m, UsdShade.Tokens.strongerThanDescendants, "physics"); feet += 1
    print(f"[GAIT] 학습 때 물리 값: 발 {feet}, 링크 {links}", flush=True)


class Robot:
    def __init__(self, i, spawn):
        self.ns, self.path = f"robot{i}", f"/World/Go2_{i}"; x, y, yaw = spawn; self.spawn = (x, y, math.radians(yaw))
        self.cmd = np.zeros(3, np.float32); self.want = np.zeros(3, np.float32); self.cmd_t = -9.0
        self.falls = 0; self.trail = []; self.last_fall = -9.0; self.first = True; self.step = 0; self.calm = 99

    def build(self, stage, world, usd):
        T1.add_reference_to_stage(usd, self.path)
        for p in stage.Traverse():
            if str(p.GetPath()).startswith(self.path + "/") and p.IsA(UsdPhysics.RevoluteJoint):
                d = UsdPhysics.DriveAPI.Get(p, "angular")
                if d: d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(0.0)
        self.art = world.scene.add(SingleArticulation(prim_path=self.path, name=self.ns, position=np.array([*self.spawn[:2], 0.42]), orientation=self.quat(self.spawn[2])))

    @staticmethod
    def quat(yaw): return np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], np.float32)

    def ready(self):
        n = list(self.art.dof_names); self.s2m = np.array([n.index(j) for j in JOINTS]); self.m2s = np.array([JOINTS.index(j) for j in n])
        self.q0 = REST[self.m2s]; self.lim = np.array([45.43 if "calf" in j else 23.7 for j in n], np.float32)
        from omni.physx import get_physx_scene_query_interface
        self.sq = get_physx_scene_query_interface()

    def ground(self, pos, yaw):
        """발밑 높이 187점: 몸 높이 - 바닥 높이 - 0.5. 몸 바로 위에서 아래로 쏘고 제 몸에 맞은 것은 건너뛴다 (팀원 raycast_height_scan 과 같은 계산)"""
        c, s = math.cos(yaw), math.sin(yaw); X = pos[0] + c * GRID[:, 0] - s * GRID[:, 1]; Y = pos[1] + s * GRID[:, 0] + c * GRID[:, 1]; z = float(pos[2]); out = np.zeros(len(GRID), np.float32); me = self.path + "/"
        for i, (x, y) in enumerate(zip(X.tolist(), Y.tolist())):
            top = z + 0.22; g = 0.0
            for _ in range(4):
                h = self.sq.raycast_closest((x, y, top), (0.0, 0.0, -1.0), 2.5)
                if not h["hit"]: break
                if str(h["collision"]).startswith(me): top = float(h["position"][2]) - 0.02; continue
                g = float(h["position"][2]); break
            out[i] = z - g - 0.5
        return np.clip(out, -1, 1)

    def put(self, x, y, yaw):
        c = self.art.get_articulation_controller(); c.set_gains(kps=np.zeros(12, np.float32), kds=np.zeros(12, np.float32)); c.set_max_efforts(self.lim)
        self.policy = torch.jit.load(str(ROUGH_PT if ROUGH else T1.MIXED_74K_POLICY_PATH), map_location="cpu").eval()
        self.art.set_world_pose(position=np.array([x, y, 0.42]), orientation=self.quat(yaw)); z = np.zeros(3, np.float32)
        self.art.set_linear_velocity(z); self.art.set_angular_velocity(z); self.art.set_joint_positions(self.q0); self.art.set_joint_velocities(np.zeros(12, np.float32))
        self.act = np.zeros(12, np.float32); self.target = self.q0.copy(); self.step = 0; self.mix = 0.0

    def fell(self, pos, yaw):
        t = sim_t(); self.falls += 1; again = t - self.last_fall < 6.0; self.last_fall = t
        to = (float(pos[0]), float(pos[1]), yaw)
        if A.fall_reset == "spawn": to = self.spawn
        elif again and self.trail: to = self.trail[0]             # 금방 또 넘어지면 조금 전 지나온 자리로
        print(f"[FALL] {self.ns} #{self.falls} t={t:.1f} ({pos[0]:.2f},{pos[1]:.2f}) → ({to[0]:.2f},{to[1]:.2f})", flush=True); self.put(*to)

    def physics(self):                                            # 원본 on_physics_step 과 같은 계산
        if self.first: self.put(*self.spawn); self.first = False
        q = self.art.get_joint_positions().astype(np.float32); qd = self.art.get_joint_velocities().astype(np.float32)
        if self.step % 4 == 0:
            pos, quat = self.art.get_world_pose(); g = T1.gravity_from_quat(quat)
            if g[2] > -0.25 or pos[2] < 0.08: return self.fell(pos, self.yaw)
            # 원본은 명령이 0 이 되는 즉시 정책을 끄고 서 있는 자세로 고정한다 → 걷던 중이면 앞으로 넘어진다. 몸이 멈출 때까지는 정책이 걷게 둔다
            still = np.all(np.abs(self.cmd) < 0.04); v = float(np.linalg.norm(self.art.get_linear_velocity()[:2])); self.calm = self.calm + 1 if still and v < 0.15 else (0 if not still or v > 0.3 else self.calm)
            # rough_fast 는 출발할 때만 0.12초 동안 부드럽게 힘을 넣는다. 멈출 때 천천히 빼면 오히려 더 기울었다 (평균 13도, 바로 세우면 7도. 시험 40번씩)
            if ROUGH: self.mix = 0.0 if still and self.calm >= 15 else min(1.0, self.mix + 0.02 / 0.12) if not still or self.mix > 0.0 or v > 0.3 else 0.0
            if (self.mix <= 0.0) if ROUGH else (still and self.calm >= 15): self.act[:] = 0; self.target = self.q0.copy()
            else:
                R = quat_to_rot_matrix(quat); w = (R.T @ self.art.get_angular_velocity()).astype(np.float32)
                if ROUGH: o = np.concatenate([R.T @ self.art.get_linear_velocity(), w, g, self.cmd, q[self.s2m] - REST, qd[self.s2m], self.act, self.ground(pos, math.atan2(R[1, 0], R[0, 0]))]).astype(np.float32)
                else: o = np.concatenate([w * 0.25, g, self.cmd * CMD_SCALE, q[self.s2m] - REST, qd[self.s2m] * 0.05, self.act]).astype(np.float32)
                with torch.no_grad(): self.act = np.clip(self.policy(torch.from_numpy(o)[None])[0].numpy(), -10, 10).astype(np.float32) * (self.mix if ROUGH else 1.0)
                self.target = (REST + self.act * 0.25)[self.m2s]
        eff = np.clip(KP * (self.target - q) - KD * qd, -self.lim, self.lim); self.art.apply_action(ArticulationAction(joint_efforts=eff)); self.step += 1
        if self.rec is not None: self.rec.append((q, qd, eff, *self.art.get_world_pose(), self.art.get_linear_velocity(), self.art.get_angular_velocity()))

    yaw = 0.0; rec = None; v_old = None

    def read(self):
        self.pos, self.q = self.art.get_world_pose(); self.R = quat_to_rot_matrix(self.q); self.yaw = math.atan2(self.R[1, 0], self.R[0, 0])
        self.v = self.R.T @ self.art.get_linear_velocity(); self.w = self.R.T @ self.art.get_angular_velocity()


class Sweep:
    """광선 라이다 한 바퀴를 5프레임에 나눠 쏜다 (한 프레임에 몰면 화면 갱신이 밀려 RTX 라이다 조각이 버려진다).
    맞은 곳을 지도 좌표로 모았다가 마지막 프레임의 로봇 자리에서 본 거리로 바꿔 낸다 (움직이며 생기는 일그러짐 없음). 잰 줄이 없는 각도는 NaN, 안 맞음은 inf."""
    def __init__(self, sq, r, n, z=0.30, rmax=12.0, parts=5): self.sq, self.r, self.n, self.z, self.rmax, self.parts, self.j, self.buf = sq, r, n, z, rmax, parts, 0, []

    def tick(self):
        r, n = self.r, self.n; i = np.arange(self.j * n // self.parts, (self.j + 1) * n // self.parts); a = -math.pi + i * 2 * math.pi / n + r.yaw; o = r.pos[:2].copy(); d = np.array([self.cast(o, math.cos(b), math.sin(b)) for b in a]); self.buf.append((o, a, d)); self.j += 1
        if self.j < self.parts: return None
        self.j = 0; out = np.full(n, np.nan, np.float32)
        for o, a, d in self.buf:
            hit = np.isfinite(d); f = np.where(hit, d, 1e3); v = o[:, None] + f * np.vstack((np.cos(a), np.sin(a))) - r.pos[:2, None]; rr = np.hypot(*v); k = np.round((np.arctan2(v[1], v[0]) - r.yaw + math.pi) / (2 * math.pi / n)).astype(int) % n
            for q, x in zip(k, np.where(hit, rr, np.inf)): out[q] = np.fmin(out[q], x)
        self.buf = []; return out

    def cast(self, o, c, s):
        d = 0.18
        for _ in range(6):
            h = self.sq.raycast_closest((float(o[0] + c * d), float(o[1] + s * d), self.z), (c, s, 0.0), self.rmax - d)
            if not h["hit"]: return np.inf
            d += h["distance"]
            if not str(h["collision"]).startswith(self.r.path + "/"): return d
            d += 0.02
        return np.inf


def sim_t():
    try: return float(og.Controller.get(og.Controller.attribute("/Int4/T.outputs:simulationTime")))
    except Exception: return 0.0


def graph(cam, lidars):
    K = og.Controller.Keys; P = "isaacsim.ros2.bridge."
    nodes = [("Tick", "omni.graph.action.OnPlaybackTick"), ("Ctx", P + "ROS2Context"), ("T", "isaacsim.core.nodes.IsaacReadSimulationTime"), ("Clock", P + "ROS2PublishClock")]
    vals = [("Clock.inputs:topicName", "/clock")]; con = [("Tick.outputs:tick", "Clock.inputs:execIn"), ("Ctx.outputs:context", "Clock.inputs:context"), ("T.outputs:simulationTime", "Clock.inputs:timeStamp")]

    def add(name, kind, **kw):
        nodes.append((name, P + kind)); vals.extend((f"{name}.inputs:{k}", v) for k, v in kw.items())
        con.extend([("Tick.outputs:tick", f"{name}.inputs:execIn"), ("Ctx.outputs:context", f"{name}.inputs:context")])
    rp, f = cam.get_render_product_path(), "robot1/FrontCamera"; c = "/robot1/camera/"      # 주기는 원본과 같다 (깊이 3, RGB 6 프레임 건너뜀)
    add("Depth", "ROS2CameraHelper", renderProductPath=rp, topicName=c + "depth/image_raw", type="depth", frameId=f, frameSkipCount=3)
    add("Info", "ROS2CameraInfoHelper", renderProductPath=rp, topicName=c + "camera_info", frameId=f, frameSkipCount=3)
    if not A.no_rgb: add("Rgb", "ROS2CameraHelper", renderProductPath=rp, topicName=c + "image_raw", type="rgb", frameId=f, frameSkipCount=6)
    for ns, path in lidars.items():
        add("Scan_" + ns, "ROS2RtxLidarHelper", renderProductPath=path, topicName=f"/{ns}/scan", type="laser_scan", frameId=f"{ns}/lidar", resetSimulationTimeOnStop=True, useSystemTime=False)
    og.Controller.edit({"graph_path": "/Int4", "evaluator_name": "execution"}, {K.CREATE_NODES: nodes, K.SET_VALUES: vals, K.CONNECT: con})


class HeadCam:
    """가상 짐벌 (qownsdud_home 의 poc_visual_hospital_fire.py 방식 참고): 로봇에 붙이지 않은 카메라를 프레임마다 robot1 위로 옮긴다. 몸이 흔들려도 화면은 수평이고, 무게 · 충돌이 없어 걷기에 영향이 없다"""
    EVERY = A.head_every; W, H = map(int, A.head_res.split("x"))

    def __init__(self, stage, r):
        from pxr import UsdGeom
        self.r = r; c = UsdGeom.Camera.Define(stage, "/World/HeadCam"); c.CreateFocalLengthAttr(11.0); c.CreateHorizontalApertureAttr(20.955); c.CreateVerticalApertureAttr(15.716); c.CreateClippingRangeAttr(Gf.Vec2f(0.05, 50.0)); self.op = c.AddTransformOp()
        self.rp = rep.create.render_product("/World/HeadCam", (self.W, self.H)); self.an = rep.AnnotatorRegistry.get_annotator("rgb"); self.an.attach([self.rp]); self.pan = 0.0; self.look = None; self.at = None; self.k = 0; self.sent = 0; self.f = open(Path(A.trace).with_name("head.csv"), "w", buffering=1) if A.trace else None; self.f and self.f.write("t,yaw\n")

    def start(self, ros):
        from geometry_msgs.msg import PointStamped, PoseStamped
        from sensor_msgs.msg import Image
        self.ros, self.Img, self.PS = ros, Image, PoseStamped; n = ros.n; self.ip = n.create_publisher(Image, "/robot1/head/image_raw", 2); self.pp = n.create_publisher(PoseStamped, "/robot1/head/pose", 10)
        n.create_subscription(PointStamped, "/robot1/head/look", lambda m: setattr(self, "look", (m.point.x, m.point.y, sim_t())), 2)

    def tick(self, t, dt=0.02):
        """world.step 뒤에 부른다: (1) 앞에서 그린 그림을 보내고 (2) 다음 프레임의 카메라 자리를 정한다"""
        j = self.k % self.EVERY; self.k += 1
        if j == 3 and self.at is not None:
            d = self.an.get_data()
            if d is not None and getattr(d, "size", 0) >= self.W * self.H * 4:
                st, e, R = self.at; m = self.Img(); m.header.stamp = self.ros.stamp(st); m.header.frame_id = "robot1/odom"; m.width, m.height, m.encoding, m.step = self.W, self.H, "rgb8", self.W * 3; m.data = np.ascontiguousarray(np.asarray(d).reshape(self.H, self.W, 4)[:, :, :3]).tobytes()
                p = self.PS(); p.header = m.header; p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, e); q = Gf.Matrix3d(*R.T.flatten().tolist()).ExtractRotation().GetQuat(); o = p.pose.orientation; o.w = q.GetReal(); o.x, o.y, o.z = map(float, q.GetImaginary()); self.pp.publish(p); self.ip.publish(m); self.sent += 1
        if j == A.head_renders: self.rp.hydra_texture.set_updates_enabled(False)
        if j == self.EVERY - 1: self.rp.hydra_texture.set_updates_enabled(True)          # 찍는 동안 (3장) 은 카메라를 세워 둔다: 그림이 한두 장 늦게 나와도 적어 둔 자리와 맞는다
        r = self.r; tri = 4 * abs((t / 9.0) % 1 - 0.5) - 1; want = math.radians(85) * tri          # 9초에 한 번 왕복
        if self.look and t - self.look[2] < 1.5: want = math.atan2(self.look[1] - r.pos[1], self.look[0] - r.pos[0]) - r.yaw; want = math.atan2(math.sin(want), math.cos(want))
        self.pan += float(np.clip(np.clip(want, -1.75, 1.75) - self.pan, -1.85 * dt, 1.85 * dt)); y = r.yaw + self.pan; b = math.radians(-12); self.f and j == 0 and self.f.write(f"{t:.2f},{y:.3f}\n"); f = np.array([math.cos(y) * math.cos(b), math.sin(y) * math.cos(b), math.sin(b)]); e = r.pos + r.R @ np.array([0.21, 0, 0.15]) + [0, 0, 0.12]
        g = e + f
        if j not in (1, 2): self.op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, e)), Gf.Vec3d(*map(float, g)), Gf.Vec3d(0, 0, 1)).GetInverse())
        if j == 0: right = np.array([math.sin(y), -math.cos(y), 0.0]); self.at = (t, e, np.stack([right, np.cross(f, right), f], 1))          # 광학 좌표: X 오른쪽, Y 아래, Z 앞


class CamGuard:
    """창을 띄우면 뷰포트에서 앞 카메라를 골라 마우스로 움직일 수 있다. 그러면 깊이 · 사람 위치가 통째로 틀어져 가짜 벽이 생긴다 → 잠그고, 그래도 움직이면 제자리로"""
    def __init__(self, stage, prim):
        from pxr import Sdf, UsdGeom
        self.stage, self.x = stage, UsdGeom.Xformable(prim); prim.CreateAttribute("omni:kit:cameraLock", Sdf.ValueTypeNames.Bool).Set(True)
        self.order = self.x.GetXformOpOrderAttr().Get(); self.ops = [(o.GetAttr(), o.Get()) for o in self.x.GetOrderedXformOps()]; self.home = self.x.GetLocalTransformation()

    def check(self):
        if Gf.IsClose(self.x.GetLocalTransformation(), self.home, 1e-3): return False
        from pxr import Usd
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):        # 창에서 바꾼 값보다 위 층에 써야 되돌아간다
            self.x.GetXformOpOrderAttr().Set(self.order); [at.Set(v) for at, v in self.ops]
        print("[CAM] 앞 카메라가 움직여져 있어 제자리로 되돌림", flush=True); return True


class SecondWindow:
    """robot2 전용 창. 로봇 센서 카메라가 아니라 보기 전용 카메라라서 마우스로 움직여도 탐색에 영향이 없다"""
    def __init__(self, stage):
        from omni.kit.viewport.utility import create_viewport_window, get_active_viewport_window
        from pxr import UsdGeom
        self.cam = "/World/View_robot2"; c = UsdGeom.Camera.Define(stage, self.cam); c.CreateFocalLengthAttr(18.0); c.CreateClippingRangeAttr(Gf.Vec2f(0.05, 1000.0)); self.eye = None
        main = get_active_viewport_window(); self.main = main.viewport_api
        self.win = create_viewport_window("robot2", width=W // 2 * 2, height=H + 40, position_x=60, position_y=60, camera_path=self.cam); self.api = self.win.viewport_api; self.api.resolution = (W, H)
        for _ in range(3): app.update()
        try: self.win.move_to_new_os_window()
        except Exception as e: print(f"[VIEW] robot2 창을 따로 떼지 못해 Isaac 창 안에 둔다: {e}", flush=True)
        print("[VIEW] 창 2개: Isaac 기본 화면 = robot1, 'robot2' 창 = robot2", flush=True)


class Ros:
    def __init__(self, robots):
        import rclpy
        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.Time, self.TF, self.Odom, self.Scan, self.TFM = Time, TransformStamped, Odometry, LaserScan, TFMessage; rclpy.init(); n = self.n = rclpy.create_node("int4_sim")
        self.ex = SingleThreadedExecutor(); self.ex.add_node(n); self.robots = robots
        self.tfp = n.create_publisher(TFMessage, "/tf", 10); self.tfs = n.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom = {r.ns: n.create_publisher(Odometry, f"/{r.ns}/odom", 10) for r in robots}; self.scan = n.create_publisher(LaserScan, "/robot2/scan", 5) if A.lidar2 == "ray" else None; self.scan1 = n.create_publisher(LaserScan, "/robot1/scan" if A.lidar1 == "ray" else "/robot1/scan_ray", 5) if A.slam_scan or A.lidar1 == "ray" else None
        for r in robots: n.create_subscription(Twist, f"/{r.ns}/cmd_vel", lambda m, r=r: self.on_cmd(r, m), 1)
        st = [self.tf(f"{r.ns}/base", f"{r.ns}/lidar", (0, 0, 0.14), (1, 0, 0, 0), 0.0) for r in robots]
        a = math.radians(18) / 2; cam = (math.cos(a), 0, math.sin(a), 0)       # 몸 기준 (+X 앞) 카메라 자세 → 광학 좌표 (Z 앞, X 오른쪽)
        st.append(self.tf("robot1/base", "robot1/FrontCamera", (0.32, 0, 0.06), self.mul(cam, (0.5, -0.5, 0.5, -0.5)), 0.0)); self.tfs.publish(TFMessage(transforms=st))

    @staticmethod
    def mul(a, b):
        w, x, y, z = a; W_, X, Y, Z = b
        return (w*W_-x*X-y*Y-z*Z, w*X+x*W_+y*Z-z*Y, w*Y-x*Z+y*W_+z*X, w*Z+x*Y-y*X+z*W_)

    def on_cmd(self, r, m): r.want[:] = np.clip(np.nan_to_num([m.linear.x, m.linear.y, m.angular.z]), [-0.8, -0.6, -1.2], [2.0, 0.6, 1.2]); r.cmd_t = sim_t()

    def stamp(self, t): return self.Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))

    def tf(self, parent, child, p, q, t):
        m = self.TF(); m.header.stamp = self.stamp(t); m.header.frame_id = parent; m.child_frame_id = child; v, o = m.transform.translation, m.transform.rotation
        v.x, v.y, v.z = map(float, p); o.w, o.x, o.y, o.z = map(float, q); return m

    def state_topics(self):
        """--state-topics: 물리 한 칸 (1/200 초) 마다 모은 관절 · IMU 를 그 시각으로, 정답 위치는 화면 한 장마다. IMU 는 잡음이 없는 값이다: 각속도 (몸 기준), 가속도 (몸 기준, 중력 포함: 가만히 서 있으면 z = +9.81)"""
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, JointState
        n = self.n; self.Imu, self.JS = Imu, JointState; self.imup = n.create_publisher(Imu, "/robot1/imu", 50); self.jsp = n.create_publisher(JointState, "/robot1/joint_states", 50); self.gtp = n.create_publisher(Odometry, "/robot1/ground_truth", 10); self.robots[0].rec = []

    def publish_state(self, t):
        r = self.robots[0]; B, r.rec = r.rec, []; names = list(r.art.dof_names)
        for i, (q, qd, eff, _pos, quat, v, w) in enumerate(B):
            st = self.stamp(max(0.0, t - (len(B) - 1 - i) / 200)); R = quat_to_rot_matrix(quat); acc = (v - r.v_old) * 200 if r.v_old is not None else np.zeros(3); r.v_old = v
            j = self.JS(); j.header.stamp = st; j.name = names; j.position, j.velocity, j.effort = q.astype(float).tolist(), qd.astype(float).tolist(), eff.astype(float).tolist(); self.jsp.publish(j)
            m = self.Imu(); m.header.stamp = st; m.header.frame_id = "robot1/base"; a = R.T @ (acc + [0, 0, 9.81]); g = R.T @ w; o = m.orientation; o.w, o.x, o.y, o.z = map(float, quat)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, a); m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, g); self.imup.publish(m)
        m = self.Odom(); m.header.stamp = self.stamp(t); m.header.frame_id = "map"; m.child_frame_id = "robot1/base"; p = m.pose.pose; p.position.x, p.position.y, p.position.z = map(float, r.pos); p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = map(float, r.q)
        tw = m.twist.twist; tw.linear.x, tw.linear.y, tw.linear.z = map(float, r.v); tw.angular.x, tw.angular.y, tw.angular.z = map(float, r.w); self.gtp.publish(m)

    def publish(self, t):
        self.tfp.publish(self.TFM(transforms=[self.tf(f"{r.ns}/odom", f"{r.ns}/base", r.pos, r.q, t) for r in self.robots]))
        for r in self.robots:
            m = self.Odom(); m.header.stamp = self.stamp(t); m.header.frame_id = f"{r.ns}/odom"; m.child_frame_id = f"{r.ns}/base"; p = m.pose.pose
            p.position.x, p.position.y, p.position.z = map(float, r.pos); p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = map(float, r.q)
            m.twist.twist.linear.x, m.twist.twist.linear.y = float(r.v[0]), float(r.v[1]); m.twist.twist.angular.z = float(r.w[2]); self.odom[r.ns].publish(m)
        for _ in range(4): self.ex.spin_once(timeout_sec=0)

    def send_scan(self, t, rng, ns="robot2"):
        m = self.Scan(); m.header.stamp = self.stamp(t); m.header.frame_id = f"{ns}/lidar"; n = len(rng); m.angle_min = -math.pi; m.angle_increment = 2 * math.pi / n
        m.angle_max = math.pi - m.angle_increment; m.range_min = 0.2; m.range_max = 12.0; m.scan_time = 0.1; m.ranges = rng.tolist()
        if ns == "robot1" and A.lidar1 == "ray": m.range_max = 30.0; m.ranges = np.where(np.isnan(rng), 0.0, np.where(np.isinf(rng), -1.0, rng)).tolist()      # RTX 라이다와 같은 약속: 안 맞음 = -1 (매퍼가 빈칸으로 칠함), 재지 않은 각도 = 0 (아무것도 안 함)
        (self.scan if ns == "robot2" else self.scan1).publish(m)


def follow(sq, view, who, r1, r2, eye):
    """보기용 카메라의 다음 (눈, 목표). 벽 · 천장 뒤로 넘어가면 앞으로 당긴다"""
    if view.startswith("fix:"): c = np.array(list(map(float, view[4:].split(",")))); e, tg = c[:3], c[3:]
    elif view == "both":
        tg = (r1.pos + r2.pos) / 2; e = tg + [3.2, -2.2, 1.9]; e[0] = min(e[0], 9.0); e[1] = max(e[1], -1.8)
    else: f = np.array([math.cos(who.yaw), math.sin(who.yaw), 0]); e = who.pos - 2.4 * f + [0, 0, 1.4]; tg = who.pos + 0.8 * f
    o = tg + [0, 0, 0.3] if view == "both" else who.pos + [0, 0, 0.45]; v = e - o; L = float(np.linalg.norm(v)); v = v / L
    hit = sq.sweep_sphere_closest(0.12, tuple(map(float, o)), tuple(map(float, v)), L) if view[:4] != "fix:" else {"hit": False}
    if hit["hit"]: e = o + v * max(0.5, hit["distance"] - 0.05)
    al = 1.0 if eye is None or np.linalg.norm(e - eye[0]) > 5 else 0.06
    return (e, tg) if eye is None else (eye[0] + al * (e - eye[0]), eye[1] + max(al, 0.12) * (tg - eye[1]))


POSE = {"stand": (0.0, 0.0), "side": (90.0, 0.0), "prone": (0.0, 90.0)}      # (rotY, rotX) [도]. 모델은 서서 -Y 를 본다 → X 로 90도 = 엎드림, Y 로 90도 = 옆으로 누움. test1 36b0a7d 는 두 이름이 서로 바뀌어 있다


def fold_arms(mount):
    """모델은 두 팔을 옆으로 벌린 자세라 옆으로 눕히면 팔 하나로 서서 몸이 0.9 m 떠 있다 → 아래쪽 (왼) 팔은 앞으로, 위쪽 (오른) 팔은 몸 옆으로 내린다.
    팔 뼈에 달린 점만 어깨를 축으로 돌린다 (뼈대 애니메이션은 쓰지 않으므로 점을 바꾸면 그대로 보이고, 충돌 모양도 같은 점으로 만들어진다)"""
    from pxr import Usd, UsdGeom, UsdSkel, Vt
    R = [q for q in Usd.PrimRange(mount)]; sk = next(UsdSkel.Skeleton(q) for q in R if q.IsA(UsdSkel.Skeleton)); J = list(sk.GetJointsAttr().Get()); B = sk.GetBindTransformsAttr().Get(); n = 0
    def rot(axis, deg): return np.array(Gf.Matrix3d(Gf.Rotation(Gf.Vec3d(*axis), deg)))      # 행 벡터: p' = p @ M  # noqa: E704
    arms = []
    for name, M in (("L_Upperarm", rot((0, 0, 1), -80)), ("R_Upperarm", rot((0, 1, 0), -75))):      # 왼팔 +X → -Y (앞), 오른팔 -X → -Z (아래)
        k = next(i for i, q in enumerate(J) if q.endswith("/" + name)); arms.append((np.array([i for i, q in enumerate(J) if q == J[k] or q.startswith(J[k] + "/")]), np.array(B[k].ExtractTranslation()), M))
    for q in R:
        if not q.IsA(UsdGeom.Mesh): continue
        b = UsdSkel.BindingAPI(q); I, Wt = b.GetJointIndicesPrimvar(), b.GetJointWeightsPrimvar(); m = UsdGeom.Mesh(q); P = m.GetPointsAttr().Get()
        if not P or not I or I.Get() is None: continue
        P = np.array(P, float); e = I.GetElementSize(); idx = np.array(I.Get()); w = np.array(Wt.Get(), float)
        if len(idx) != len(P) * e: continue                                  # 통째로 한 뼈에 달린 것 (눈 등)
        own = b.GetJointsAttr().Get(); idx = np.array([J.index(x) for x in own])[idx] if own else idx
        idx, w = idx.reshape(-1, e), w.reshape(-1, e); G = np.array(b.GetGeomBindTransformAttr().Get() or Gf.Matrix4d(1.0)); X = P @ G[:3, :3] + G[3, :3]; Y = X.copy(); N = m.GetNormalsAttr().Get(); fv = np.array(m.GetFaceVertexIndicesAttr().Get()); N = None if not N else np.array(N, float)
        for ids, c, M in arms:
            a = (w * np.isin(idx, ids)).sum(1, keepdims=True); Y += a * ((X - c) @ M + c - X)
            if N is not None and len(N) in (len(P), len(fv)): k = a if len(N) == len(P) else a[fv]; N = N * (1 - k) + (N @ M) * k
        m.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(((Y - G[3, :3]) @ np.linalg.inv(G[:3, :3])).astype(np.float32))); n += 1
        if N is not None: m.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy((N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-6)).astype(np.float32)))
        m.CreateExtentAttr().Set(UsdGeom.PointBased.ComputeExtent(m.GetPointsAttr().Get()))
    return n


def spawn_people(stage, root, text):
    """사람을 자세대로 놓고 바닥에 닿게 한다 (방법은 test1 36b0a7d 의 spawn_hospital_people 참고). 자세가 있는 누운 사람의 x,y 는 발 자리, 방향은 yaw"""
    from pxr import Usd, UsdGeom
    UsdGeom.Xform.Define(stage, "/World/HospitalPeople"); out = []
    for i, p in enumerate(text.split(";")):
        f = p.split(","); x, y, yaw = map(float, f[:3]); pose = f[3].strip() if len(f) > 3 else "stand"; ry, rx = POSE[pose]
        m = UsdGeom.Xform.Define(stage, f"/World/HospitalPeople/Person_{i+1}"); t = m.AddTranslateOp(); t.Set(Gf.Vec3d(x, y, 0)); m.AddRotateZOp().Set(yaw); m.AddRotateYOp().Set(ry); m.AddRotateXOp().Set(rx)
        if not stage.DefinePrim(f"{m.GetPath()}/Character").GetReferences().AddReference(f"{root.rstrip('/')}/{T1.PERSON_ASSET_REL}"): print(f"[PEOPLE] {i+1} 번 사람 파일을 못 불러옴", flush=True); continue
        if pose == "side": fold_arms(m.GetPrim())
        V = []
        for q in Usd.PrimRange(m.GetPrim()):
            if q.IsA(UsdGeom.Mesh) and UsdGeom.Mesh(q).GetPointsAttr().Get(): M = np.array(UsdGeom.Xformable(q).ComputeLocalToWorldTransform(Usd.TimeCode.Default())); V.append(np.array(UsdGeom.Mesh(q).GetPointsAttr().Get(), float) @ M[:3, :3] + M[3, :3])
        V = np.concatenate(V); t.Set(Gf.Vec3d(x, y, -float(np.percentile(V[:, 2], 3) if pose == "side" else V[:, 2].min())))      # 경계 상자는 팔 벌린 크기라 쓰지 않는다. 옆으로 누우면 앞으로 뻗은 손이 몸보다 조금 낮아 몸 기준으로 맞춘다
        if A.people_light == "on": L = UsdLux.SphereLight.Define(stage, f"/World/HospitalPeople/Light_{i+1}"); L.CreateRadiusAttr(0.15); L.CreateIntensityAttr(4000.0); UsdGeom.Xformable(L.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(x, y, 2.2))      # fc440aa 와 같은 조명
        out.append((x, y, pose, np.round(V.max(0) - V.min(0), 2).tolist()))
    return out


def solid_people(stage):
    """사람 캐릭터에는 충돌 모양이 없어 광선 라이다에 안 보이고 로봇이 뚫고 지나간다 (E13) → 보이는 메시 그대로 움직이지 않는 충돌 모양을 붙인다"""
    from pxr import Usd, UsdGeom; n = 0
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/HospitalPeople"), Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)):
        if p.IsInstance(): p.SetInstanceable(False)
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/HospitalPeople")):
        if p.IsA(UsdGeom.Mesh): UsdPhysics.CollisionAPI.Apply(p); UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr("none"); n += 1
    print(f"[PEOPLE] 충돌 모양을 붙인 메시 {n} 개", flush=True)


def main():
    T1.enable_extension("isaacsim.ros2.bridge"); T1.enable_extension("isaacsim.sensors.rtx"); app.update()
    root = T1.get_assets_root_path(); ctx = omni.usd.get_context(); ctx.open_stage(T1.HOSPITAL_USD)
    for _ in range(5): app.update()
    stage = ctx.get_stage(); print(f"[SCENE] {T1.prune_hospital_scene(stage)} 개 끔 (원본과 같은 정리)", flush=True)
    if not A.no_people:
        if A.people: print("[PEOPLE]", spawn_people(stage, root, A.people), flush=True)
        else: print("[PEOPLE]", T1.spawn_hospital_people(stage, root), [(round(p[1], 2), round(p[2], 2)) for p in T1.HOSPITAL_PEOPLE_SPAWNS], flush=True)
        if A.people_solid == "on": solid_people(stage)
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 200, rendering_dt=1 / 50)
    robots = [Robot(i + 1, tuple(map(float, s.split(",")))) for i, s in enumerate(A.spawns.split(";"))]
    for r in robots: r.build(stage, world, root + "/Isaac/Robots/Unitree/Go2/go2.usd")
    if ROUGH: train_physics(stage, world.get_physics_context().prim_path, [r.path for r in robots])
    r1, r2 = robots; a = math.radians(18) / 2                      # 카메라 · 전조등 값은 원본 main() 그대로
    cam = world.scene.add(T1.Camera(prim_path=r1.path + "/base/FrontCamera", name="cam1", frequency=15, resolution=(320, 240), translation=np.array([0.32, 0, 0.06]),
                                    orientation=np.array([math.cos(a), 0, math.sin(a), 0], np.float32), annotator_device="cpu"))
    cam.set_clipping_range(0.05, 50.0)
    for k, v in (("focalLength", 20.955 / 2 / math.tan(math.radians(A.cam_fov) / 2) if A.cam_fov else 11.0), ("horizontalAperture", 20.955), ("verticalAperture", 15.716)): cam.prim.GetAttribute(k).Set(v)
    L = UsdLux.SphereLight.Define(stage, r1.path + "/base/FrontCamera/Headlight"); L.CreateRadiusAttr(0.08); L.CreateIntensityAttr(15000.0)
    lid = {}
    for r in robots:
        if (A.lidar1 if r is r1 else A.lidar2) == "ray": continue
        _, p = omni.kit.commands.execute("IsaacSensorCreateRtxLidar", path="/Lidar360", parent=r.path + "/base", config="Slamtec_RPLIDAR_S2E", translation=Gf.Vec3d(0, 0, 0.14))
        lid[r.ns] = rep.create.render_product(str(p.GetPath()), resolution=(128, 128), render_vars=["GenericModelOutput", "RtxSensorMetadata"]).path
    world.reset(); graph(cam, lid)
    guard = CamGuard(stage, cam.prim); head = HeadCam(stage, r1) if A.head_cam else None
    for r in robots: r.ready()
    win2 = SecondWindow(stage) if A.view == "split" and not A.headless else None
    world.add_physics_callback("int4", lambda _dt: [r.physics() for r in robots]); world.play(); world.step(render=True)
    for r in robots: r.read()
    from omni.physx import get_physx_scene_query_interface
    ros = Ros(robots); head and head.start(ros); A.state_topics and ros.state_topics(); sq = get_physx_scene_query_interface()
    tr = csv.writer(open(A.trace, "w", newline="", buffering=1)) if A.trace else None
    if tr: tr.writerow("wall t robot x y z yaw up cmd_vx cmd_vy cmd_wz vx vy wz falls".split())
    sweeps = {**({"robot2": Sweep(sq, r2, 360)} if A.lidar2 == "ray" else {}), **({"robot1": Sweep(sq, r1, 720, z=0.47, rmax=30.0 if A.lidar1 == "ray" else 12.0)} if A.slam_scan or A.lidar1 == "ray" else {})}; ray_ms = 0.0
    print(f"[GAIT] 걷기 정책 {A.gait}", flush=True); print("[READY] 로봇 2대 준비", flush=True); k = 0; eye = None; who = r1; keep = 0.0; log_t = 0.0; w0 = time.time(); s0 = world.current_time; last_w, last_s = w0, s0
    while app.is_running():
        world.step(render=True); k += 1
        if k % 10 == 0: guard.check()
        if not world.is_playing(): continue
        t = sim_t(); now = world.current_time
        for r in robots:
            r.read()
            if t - r.cmd_t > 0.5: r.want[:] = 0
            r.cmd[:] = 0.65 * r.cmd + 0.35 * r.want                # 원본과 같은 부드럽게 하기
            if k % 25 == 0 and t - r.last_fall > 3 and r.R[2, 2] > 0.95: r.trail = (r.trail + [(float(r.pos[0]), float(r.pos[1]), r.yaw)])[-6:]
            if tr and k % 10 == 0: tr.writerow([round(time.time(), 2), round(t, 2), r.ns, *[round(float(x), 3) for x in (*r.pos, r.yaw, r.R[2, 2], *r.cmd, *r.v[:2], r.w[2])], r.falls])
        ros.publish(t)
        if head: head.tick(t)
        if A.state_topics: ros.publish_state(t)
        c0 = time.perf_counter()
        for ns, sw in sweeps.items():
            o = sw.tick()
            if o is not None: ros.send_scan(t, o, ns)
        ray_ms += (time.perf_counter() - c0) * 1e3
        # 보기용 카메라: 뒤에서 부드럽게 따라간다
        view = A.view
        if view == "auto":
            if np.abs(r2.cmd).max() > 0.05: who = r2; keep = t
            elif t - keep > 3: who = r1
        elif view in ("robot1", "robot2"): who = r1 if view == "robot1" else r2
        eye = follow(sq, view, who, r1, r2, eye); set_camera_view(eye=eye[0], target=eye[1], **({"viewport_api": win2.main} if win2 else {}))
        if win2: win2.eye = follow(sq, view, r2, r1, r2, win2.eye); set_camera_view(eye=win2.eye[0], target=win2.eye[1], camera_prim_path=win2.cam, viewport_api=win2.api)
        if now - log_t > 5:
            wt = time.time(); print(f"[SIM] t={t:.0f} RTF={(now-last_s)/(wt-last_w):.2f} " + " | ".join(f"{r.ns} ({r.pos[0]:.2f},{r.pos[1]:.2f}) cmd=({r.cmd[0]:.2f},{r.cmd[1]:.2f},{r.cmd[2]:.2f}) 넘어짐 {r.falls}" for r in robots) + f" | 광선 {ray_ms / max(k, 1):.1f} ms/프레임", flush=True); log_t = now; last_w, last_s = wt, now
        if not A.no_cap:
            late = (now - s0) - (time.time() - w0)
            if late > 0: time.sleep(min(late, 0.05))
            elif late < -0.2: w0, s0 = time.time(), now            # 밀린 시간은 따라잡지 않는다


try: main()
except Exception:
    import traceback; traceback.print_exc(); raise
finally: app.close()
