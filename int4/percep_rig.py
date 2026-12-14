"""E35 카메라 구성 (sim_2robots.py --rig). Isaac 안에서만 쓴다. 자리 · 렌즈는 camrig.py.
B1 = 120도 2대 (좌우 50도) 둘 다 매번 렌더, 발행만 번갈아 / B2 = 차례가 아닌 카메라는 렌더를 끔 (render product 의 hydra_texture.set_updates_enabled, 4프레임씩)
G = B 와 같은 자리, 5프레임씩 번갈아 렌더 = 카메라마다 5 Hz (둘 다 끄는 프레임을 두면 오히려 RTF 0.26 으로 느려진다) / C = 하늘 보는 전방위 어안 1대 (640 x 640, 240도) / D = 원래 앞 카메라를 좌우로 왕복
토픽: /robot1/cam_<이름>/{image_raw,depth,camera_info}. 어안 깊이는 광선 길이 (distance_to_camera), 나머지는 Z. 시각은 그 그림을 실제로 그린 시뮬 시각.
ReferenceTime 은 모든 render product 가 함께 쓰는 값이라, 꺼 둔 카메라도 새 시각으로 보인다 → 껐다 켜는 구성은 켜져 있던 마지막 프레임의 시각을 쓴다."""
import math
import numpy as np, omni.replicator.core as rep
from pxr import Gf, UsdGeom
import camrig as C
CAMS = {"B1": (C.LEFT, C.RIGHT), "B2": (C.LEFT, C.RIGHT), "G": (C.LEFT, C.RIGHT), "C": (C.FISH,)}


def quat(R):
    """회전 행렬 → w, x, y, z"""
    q = Gf.Matrix3d(*np.asarray(R, float).T.flatten().tolist()).ExtractRotation().GetQuat(); return q.GetReal(), *q.GetImaginary()


class Rig:
    def __init__(s, kind, stage, base, dt=.02):
        from isaacsim.core.nodes.bindings import _isaacsim_core_nodes as N
        s.kind, s.cams, s.k, s.core = kind, CAMS[kind], 0, N.acquire_interface(); s.rp, s.an, s.seen, s.hold, s.on, s.sent = [], [], [], [], [], [0] * len(s.cams)
        for c in s.cams:
            path = f"{base}/Cam_{c.name}"; p = UsdGeom.Camera.Define(stage, path); p.CreateClippingRangeAttr(Gf.Vec2f(.05, 50)); p.CreateHorizontalApertureAttr(20.955); p.CreateVerticalApertureAttr(20.955 * c.h / c.w); p.CreateFocalLengthAttr(20.955 / 2 / math.tan(math.radians(min(c.fov, 120) / 2)))
            M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = c.R[:, 0], -c.R[:, 1], -c.R[:, 2], c.at; p.AddTransformOp().Set(Gf.Matrix4d(*M.T.flatten().tolist()))
            if c.fish:
                q = p.GetPrim(); q.ApplyAPI("OmniLensDistortionFthetaAPI"); q.GetAttribute("omni:lensdistortion:model").Set("ftheta")
                for k, v in dict(k0=0., k1=1 / c.f, k2=0., k3=0., k4=0., maxFov=c.fov, nominalWidth=float(c.w), nominalHeight=float(c.h), opticalCenter=Gf.Vec2f(c.cx, c.cy)).items(): q.GetAttribute(f"omni:lensdistortion:ftheta:{k}").Set(v)
            rp = rep.create.render_product(path, (c.w, c.h)); an = [rep.AnnotatorRegistry.get_annotator(n) for n in ("rgb", "distance_to_camera" if c.fish else "distance_to_image_plane", "ReferenceTime")]; [a.attach([rp]) for a in an]; s.rp.append(rp); s.an.append(an); s.seen.append(None); s.hold.append(None); s.on.append(True)

    def start(s, ros):
        from sensor_msgs.msg import CameraInfo, Image
        s.ros, s.Img, n = ros, Image, ros.n; s.pub = [[n.create_publisher(Image, f"/robot1/cam_{c.name}/{t}", 2) for t in ("image_raw", "depth")] + [n.create_publisher(CameraInfo, f"/robot1/cam_{c.name}/camera_info", 2)] for c in s.cams]; s.info = []
        for c in s.cams: m = CameraInfo(); m.width, m.height = c.w, c.h; m.distortion_model = "equidistant" if c.fish else "plumb_bob"; m.k = [c.f, 0., c.cx, 0., c.f, c.cy, 0., 0., 1.]; s.info.append(m)

    def tfs(s): return [(f"robot1/cam_{c.name}", c.at, quat(c.R)) for c in s.cams]

    def want(s, i):
        """이번 프레임에 i 번 카메라를 그릴까"""
        if s.kind == "B2": return (s.k // 4) % 2 == i
        if s.kind == "G": return (s.k // 5) % 2 == i
        return True

    def tick(s, t):
        """world.step 뒤에 부른다. t = 방금 그린 프레임의 시뮬 시각"""
        for i, c in enumerate(s.cams):
            r = s.an[i][2].get_data(); ref = (int(r["referenceTimeNumerator"]), int(r["referenceTimeDenominator"])) if r else None
            if not (ref and ref[1]): continue
            done = s.core.get_sim_time_at_time(ref)          # 여기까지 그려서 넘어왔다
            if s.kind in ("B2", "G"):
                if s.hold[i] is not None and done >= s.hold[i] - 1e-3: s.send(i, c, s.hold[i]); s.hold[i] = None
            elif ref != s.seen[i] and s.k % 8 == 4 * i: s.seen[i] = ref; s.send(i, c, done)
        s.k += 1
        for i in range(len(s.cams)):
            w = s.want(i)
            if w != s.on[i]:
                s.rp[i].hydra_texture.set_updates_enabled(w); s.on[i] = w
                if not w: s.hold[i] = t          # 켜져 있던 마지막 프레임 (가장 또렷하다)

    def send(s, i, c, t):
        rgb, z = np.asarray(s.an[i][0].get_data()), np.asarray(s.an[i][1].get_data())
        if rgb.size < c.w * c.h * 4 or z.size < c.w * c.h: return
        st = s.ros.stamp(t); s.sent[i] += 1
        for p, enc, step, d in ((s.pub[i][0], "rgb8", 3 * c.w, np.ascontiguousarray(rgb.reshape(c.h, c.w, 4)[:, :, :3]).tobytes()), (s.pub[i][1], "32FC1", 4 * c.w, z.astype(np.float32).tobytes())):
            m = s.Img(); m.header.stamp, m.header.frame_id, m.width, m.height, m.encoding, m.step = st, f"robot1/cam_{c.name}", c.w, c.h, enc, step; m.data = d; p.publish(m)
        s.info[i].header.stamp, s.info[i].header.frame_id = st, f"robot1/cam_{c.name}"; s.pub[i][2].publish(s.info[i])
