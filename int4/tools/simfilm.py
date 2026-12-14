"""시뮬 시간에 맞춘 영상: 화면 그림을 N 스텝마다 한 장 받아 고정 fps 로 저장한다. RTF 가 낮아도 영상은 정확히 1배속이고, 창이 없어도 된다.
world.step(render=True) 뒤마다 tick(글자 줄들) 을 부른다. 글자는 그림 위에 바로 쓴다."""
import subprocess
import numpy as np
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Black.ttc"


class SimFilm:
    def __init__(self, stage, out, dt=0.02, every=2, res=(960, 540), cam="/World/FilmCam", focal=18.0):
        import omni.replicator.core as rep
        from pxr import Gf, UsdGeom
        c = UsdGeom.Camera.Define(stage, cam); c.CreateFocalLengthAttr(focal); c.CreateClippingRangeAttr(Gf.Vec2f(0.05, 300.0)); self.op = UsdGeom.Xformable(c).AddTransformOp()
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu"); self.rgb.attach([rep.create.render_product(cam, res)])
        self.res, self.every, self.k, self.n, self.eye = res, every, 0, 0, None
        self.p = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{res[0]}x{res[1]}", "-r", str(1 / (dt * every)), "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
        from PIL import ImageFont
        self.big, self.small = ImageFont.truetype(FONT, 26), ImageFont.truetype(FONT, 20)

    def look(self, eye, tgt, smooth=0.1):
        from pxr import Gf
        e, t = np.array(eye, float), np.array(tgt, float)
        if self.eye is not None and np.linalg.norm(e - self.eye[0]) < 3: e = self.eye[0] + smooth * (e - self.eye[0]); t = self.eye[1] + smooth * (t - self.eye[1])
        self.eye = (e, t); f = (t - e) / np.linalg.norm(t - e); r = np.cross(f, [0, 0, 1.0]); r /= np.linalg.norm(r); u = np.cross(r, f)
        self.op.Set(Gf.Matrix4d(*r, 0, *u, 0, *(-f), 0, *e, 1))

    def tick(self, lines, alarm=""):
        self.k += 1
        if self.k % self.every: return
        from PIL import Image, ImageDraw
        a = self.rgb.get_data(); w, h = self.res
        im = Image.fromarray(np.asarray(a)[:, :, :3].copy()) if a is not None and np.size(a) else Image.new("RGB", self.res)
        d = ImageDraw.Draw(im)
        for i, s in enumerate(lines): d.text((14, 10 + i * 34), s, font=self.small if i else self.big, fill="white", stroke_width=3, stroke_fill="black")
        if alarm: d.text((w // 2, h - 60), alarm, font=self.big, fill=(255, 70, 60), stroke_width=3, stroke_fill="black", anchor="mm")
        self.p.stdin.write(im.tobytes()); self.n += 1

    def close(self): self.p.stdin.close(); self.p.wait()
