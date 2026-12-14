"""임무 녹화 (벽시계로 찍힘) 를 시뮬 시간 기준 4배속으로. mission_film.py <run폴더> <정책 이름> <출력.mp4> [배속]"""
import csv, re, subprocess, sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
d, name, out = Path(sys.argv[1]), sys.argv[2], sys.argv[3]; sp = float(sys.argv[4]) if len(sys.argv) > 4 else 4.0; W, H, F = 960, 540, 10; f = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Black.ttc", 22)
T = [(float(q["wall"]), float(q["t"]), int(q["falls"]), q["robot"]) for q in csv.DictReader(open(d / "trace.csv"))]; A = np.array([x[:2] for x in T if x[3] == "robot1"]); falls = {r: np.array([x[2] for x in T if x[3] == r]) for r in ("robot1", "robot2")}
nav = (d / "nav.log").read_text(errors="ignore"); ws = [float(x) for x in re.findall(r"\[(\d+\.\d+)\] \[mission_fsm\].*(?:임무 시작|임무 종료)", nav)]; s0, s1 = np.interp([ws[0], ws[-1]], A[:, 0], A[:, 1]); t0 = float((d / "isaac.mp4.start").read_text())
dec = subprocess.Popen(["ffmpeg", "-v", "error", "-i", d / "isaac.mp4", "-vf", f"scale={W}:{H}", "-fps_mode", "cfr", "-r", str(F), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "25", "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "25", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
i, cur = -1, None
for s in np.arange(s0, s1, sp / 25):
    w = float(np.interp(s, A[:, 1], A[:, 0])); k = int((w - t0) * F)
    while i < k:
        b = dec.stdout.read(W * H * 3)
        if len(b) < W * H * 3: break
        cur = b; i += 1
    if i < k or cur is None: break
    im = Image.frombytes("RGB", (W, H), cur); g = ImageDraw.Draw(im); j = min(int(np.searchsorted(A[:, 1], s)), min(map(len, falls.values())) - 1); n = [int(v[j]) for v in falls.values()]
    g.text((12, 8), f"{name}   시뮬 {s - s0:.0f} 초   {sp:g}배속   넘어짐 정찰 {n[0]} · 보급 {n[1]}", font=f, fill=(255, 90, 80) if sum(n) else "white", stroke_width=3, stroke_fill="black"); enc.stdin.write(im.tobytes())
enc.stdin.close(); enc.wait(); dec.kill()
