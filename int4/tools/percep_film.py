#!/usr/bin/env python3
"""E35 영상. 시뮬 시각으로 프레임을 맞춘다 (RTF 가 낮아도 배속이 정확).
  percep_film.py compare out.mp4 --speed 4 [--from 0 --to 999] <run> <run> ...     위에서 본 지도 + 카메라 시야 + 카메라 화면을 구성마다 한 칸씩 나란히
  percep_film.py pass out.mp4 --person 2 [--sec 10] <run> ...                       그 사람 옆을 지나가는 10초, 1배속. 구성마다 그 사람에게 가장 가까웠던 때
  percep_film.py fish out.mp4 --from 20 --to 40 <C2 run>                            어안 원본 + 편 세 장 + YOLO 박스"""
import argparse, csv, math, re, subprocess, sys
from bisect import bisect_right
from pathlib import Path
import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1])]
import metrics as M, camrig as C, percep_metrics as PM  # noqa: E402,E401
NAME = dict(A="A 앞 120도 1대", B1="B 120도 2대 (좌우)", B2="B2", C1="C1 어안 그대로", C2="C 어안 → 3장", D="D 카메라 좌우 왕복", E="E 몸 돌려 걷기", F="F 라이다 먼저", G="G 2대 가볍게"); X0, X1, Y0, Y1 = -11.5, 11.5, -2.4, 9.6; S = 640 / (X1 - X0); HM = int((Y1 - Y0) * S); FPS = 25
_f = next(p for p in ("/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc") if Path(p).exists()); FT = {k: ImageFont.truetype(_f, k) for k in (15, 20, 24)}
px = lambda x, y: (int((x - X0) * S), int((Y1 - y) * S))  # noqa: E731


class Run:
    def __init__(s, d):
        s.d = Path(d).expanduser(); s.k = (s.d / "percep.txt").read_text().strip(); R = M.Ref(); s.P = [M.body(p) for p in (s.d / "people.txt").read_text().strip().split(";")]; rows = list(csv.DictReader(open(s.d / "trace.csv"))); A = lambda n: np.array([[float(q[k]) for k in ("wall", "t", "x", "y", "yaw", "cmd_vx", "cmd_vy")] for q in rows if q["robot"] == n]); s.T, s.T2 = A("robot1"), A("robot2"); s.t0, s.t1, _, _ = M.mission(s.d, s.T)  # noqa: E731
        s.m = PM.analyse(s.d); Y = list(csv.DictReader(open(s.d / "yolo.csv"))); s.box = {}; s.pan = [(float(q["t"]), float(q["b0"] or 0)) for q in Y if q["kind"] == "frame" and q["cam"] == "front"]; s.fr = {}
        for q in Y:
            if q["kind"] == "frame": s.fr.setdefault(q["cam"], []).append(float(q["t"])); s.box.setdefault((q["cam"], q["t"]), [])
            elif q["kind"] == "box": s.box.setdefault((q["cam"], q["t"]), []).append([float(q[k]) for k in "abcd"])
        s.hits = [(float(q["t"]), float(q["a"]), float(q["b"])) for q in Y if q["kind"] == "at" and int(q["d"])]; s.first = [min([t for t, x, y in s.hits if M.dist(g, (x, y)) < 1.5], default=9e9) for g in s.P]
        s.cams = {c.name: sorted((float(f.stem), f) for f in c.glob("*.jpg")) for c in sorted((s.d / "cams").iterdir()) if any(c.glob("*.jpg"))}; yy, xx = np.mgrid[:HM, :640]; i, j = R.ij(X0 + xx / S, Y1 - yy / S); s.bg = np.full((HM, 640, 3), 46, np.uint8); s.bg[R.area[i, j]] = (78, 74, 70); s.bg[R.wall[i, j]] = (205, 205, 205); s.maps = [C.lut(C.FISH, v)[:2] for v in C.VIEWS] if s.k[0] == "C" else None

    def at(s, T, t): return T[min(len(T) - 1, int(np.searchsorted(T[:, 1], t)))]

    def image(s, cam, t, w, h, view=None):
        L = s.cams.get(cam, []); k = bisect_right(L, t, key=lambda q: q[0]) - 1; im = np.zeros((240, 320, 3), np.uint8)
        if k >= 0: im = cv2.imread(str(L[k][1]))
        name = cam
        if view is not None: im = cv2.remap(im, *s.maps[view], cv2.INTER_LINEAR); name = C.VIEWS[view].name
        F = s.fr.get(name, []); q = bisect_right(F, t) - 1
        if q >= 0 and t - F[q] < .6:
            for b in s.box.get((name, f"{F[q]:.2f}"), []): cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (60, 230, 60), max(2, im.shape[1] // 160))
        return cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA if im.shape[1] > w else cv2.INTER_LINEAR)

    def panel(s, t):
        t = min(t, s.t1); g = s.bg.copy(); p, q = s.at(s.T, t), s.at(s.T2, t); now = int(np.searchsorted(s.T[:, 1], t)); pan = next((b for a, b in reversed(s.pan) if a <= t), 0.0) if s.k == "D" else 0.0; o = g.copy()
        for c in {"B": ("left", "right"), "G": ("left", "right"), "C": ("fish",)}.get(s.k[0], ("front",)):
            a, h = PM.VIEW[c]; a = -math.degrees(p[4]) - a - pan; cv2.ellipse(o, px(p[2], p[3]), (int(4 * S),) * 2, 0, a - h, a + h, (70, 190, 240), -1)
        g = cv2.addWeighted(o, .35, g, .65, 0); I = s.T[(s.T[:, 1] >= s.t0) & (s.T[:, 1] <= t)][::3]
        if len(I) > 1: cv2.polylines(g, [np.array([px(*r[2:4]) for r in I], np.int32)], False, (240, 160, 60), 2, cv2.LINE_AA)
        for e, f in zip(s.P, s.first):
            c = (70, 220, 70) if f <= t else (80, 80, 240)
            if e["u"].any(): cv2.line(g, px(*e["a"]), px(*(e["a"] + e["u"])), c, 8, cv2.LINE_AA)
            else: cv2.circle(g, px(*e["a"]), 7, c, -1, cv2.LINE_AA)
        for r, c in ((q, (200, 120, 220)), (p, (240, 160, 60))): cv2.circle(g, px(r[2], r[3]), 8, c, -1, cv2.LINE_AA); cv2.arrowedLine(g, px(r[2], r[3]), px(r[2] + .9 * math.cos(r[4]), r[3] + .9 * math.sin(r[4])), (255, 255, 255), 2, cv2.LINE_AA, tipLength=.35)
        k = s.k[0]; I = [s.image("left", t, 320, 240), s.image("right", t, 320, 240)] if k in "BG" else [s.image("fish", t, 160, 160), *(s.image("fish", t, 160, 120, v) for v in (1, 0, 2))] if k == "C" else [s.image("front", t, 320, 240)]; B = np.full((240, 640, 3), 24, np.uint8); x = (640 - sum(i.shape[1] for i in I)) // 2
        for i in I: y = (240 - i.shape[0]) // 2; B[y:y + i.shape[0], x:x + i.shape[1]] = i; x += i.shape[1]
        top = np.full((64, 640, 3), 30, np.uint8); z = Image.fromarray(np.vstack([top, g, B])[:, :, ::-1]); d = ImageDraw.Draw(z); w = s.T[max(0, now - 4):now + 1]; still = len(w) > 2 and s.t0 < t < s.t1 and math.dist(w[0, 2:4], w[-1, 2:4]) < .05 * max(.1, w[-1, 1] - w[0, 1]); d.text((10, 4), NAME.get(s.k, s.k), font=FT[24], fill=(255, 255, 255)); d.text((10, 37), f"시뮬 {max(0, t - s.t0):5.1f} 초    찾은 사람 {sum(f <= t for f in s.first)} / {len(s.P)}", font=FT[20], fill=(230, 230, 230))
        if t >= s.t1 - .01: d.text((470, 20), "임무 끝", font=FT[24], fill=(120, 230, 120))
        elif still: d.rectangle((520, 12, 628, 52), fill=(200, 50, 40)); d.text((545, 18), "멈춤", font=FT[24], fill=(255, 255, 255))
        return np.array(z)[:, :, ::-1]


def write(out, frames):
    p = None
    for f in frames:
        f = f[:f.shape[0] // 2 * 2, :f.shape[1] // 2 * 2]
        if p is None: p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{f.shape[1]}x{f.shape[0]}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-threads", "6", "-crf", "24", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
        p.stdin.write(np.ascontiguousarray(f).tobytes())
    p.stdin.close(); p.wait(); print(out, Path(out).stat().st_size // 1024, "KB")


def grid(L, n): L = L + [np.zeros_like(L[0])] * (-len(L) % n); return np.vstack([np.hstack(L[i:i + n]) for i in range(0, len(L), n)])


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("mode"); ap.add_argument("out"); ap.add_argument("runs", nargs="+"); ap.add_argument("--speed", type=float, default=4); ap.add_argument("--from", dest="a", type=float, default=0); ap.add_argument("--to", dest="b", type=float, default=9999); ap.add_argument("--person", type=int, default=1); ap.add_argument("--sec", type=float, default=10); ap.add_argument("--still", type=float, default=-1, help="영상 대신 이 때 (임무 시작 뒤 초) 의 그림 한 장"); A = ap.parse_args(); R = [Run(r) for r in A.runs]
    if A.mode == "pass":
        st = []
        for r in R: g = r.P[A.person - 1]; K = r.T[(r.T[:, 1] > r.t0 + 2) & (r.T[:, 1] < r.t1)]; Q = M.Ref(); d = np.array([M.dist(g, k[2:4]) if Q.los(k[2:4], g["a"]) or Q.los(k[2:4], g["c"]) else 99 for k in K]); st.append(K[int(d.argmin()), 1] - A.sec / 2); print(r.d.name, "가장 가까운 때", round(K[int(d.argmin()), 1] - r.t0, 1), "초,", round(float(d.min()), 2), "m")
        write(A.out, (grid([r.panel(a + n / FPS) for r, a in zip(R, st)], 3) for n in range(int(A.sec * FPS))))
    elif A.still >= 0: cv2.imwrite(A.out, grid([r.panel(r.t0 + A.still) for r in R], 3))
    elif A.mode == "compare": end = min(A.b, max(r.t1 - r.t0 for r in R) + 8); write(A.out, (np.hstack([r.panel(r.t0 + t) for r in R]) for t in np.arange(A.a, end, A.speed / FPS)))
    else:
        r = R[0]

        def fish(t):
            f = r.image("fish", t, 640, 640); v = [r.image("fish", t, 427, 320, i) for i in (1, 0, 2)]; z = Image.fromarray(np.hstack([f, np.vstack([np.hstack(v[:2]), np.hstack([v[2], np.full((320, 427, 3), 24, np.uint8)])])])[:, :, ::-1]); d = ImageDraw.Draw(z)
            for x, y, s in ((10, 8, f"어안 원본   시뮬 {t - r.t0:.1f} 초"), (650, 8, "왼쪽"), (1077, 8, "앞"), (650, 328, "오른쪽"), (1090, 440, "초록 상자 = YOLO 가 찾은 사람")): d.text((x, y), s, font=FT[20], fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
            return np.array(z)[:, :, ::-1]
        write(A.out, (fish(r.t0 + t) for t in np.arange(A.a, min(A.b, r.t1 - r.t0), 1 / FPS)))
