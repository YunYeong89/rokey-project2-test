#!/usr/bin/env python3
"""사람 거리 계산법을 기록 위에서 바꿔 본다 (작업 17).  depth_fix.py "<사람>"=<run> …   (INT4_DEPTH_LOG=1 로 남긴 <run>/depth/*.npz)
지금 (원본): 박스 가운데 절반 x 위 20 ~ 70% 의 깊이 가운데 25% 값 (가까운 쪽). 사람 앞의 물체나 뒤의 벽이 섞이면 그쪽 거리가 나온다"""
import math, sys
from pathlib import Path
import cv2, numpy as np


def patch(D, b, x=(.25, .75), y=(.20, .70)):
    h, w = D.shape; x0, y0, x1, y1 = b[:4]; s, t = w / 320, h / 240; a = D[max(0, int((y0 + y[0] * (y1 - y0)) * t)):max(1, int((y0 + y[1] * (y1 - y0)) * t)), max(0, int((x0 + x[0] * (x1 - x0)) * s)):max(1, int((x0 + x[1] * (x1 - x0)) * s))]
    return a[np.isfinite(a) & (a >= .35) & (a <= 9)]


def now(D, b): v = patch(D, b); return float(np.percentile(v, 25)) if v.size >= 5 else None
def median(D, b): v = patch(D, b); return float(np.median(v)) if v.size >= 5 else None
def upper(D, b): v = patch(D, b, (.3, .7), (.08, .45)); return float(np.median(v)) if v.size >= 5 else None          # 앞 물체는 아래쪽을 가린다


def peak(D, b, w=.25):
    """가장 많은 화소가 모인 거리 (0.25 m 폭). 사람 몸은 한 거리에 몰려 있고, 잔해나 배경은 퍼져 있다"""
    v = patch(D, b, (.2, .8), (.05, .75))
    if v.size < 5: return None
    s = np.sort(v); n = np.searchsorted(s, s + w) - np.arange(len(s)); i = int(n.argmax()); return float(np.median(s[i:i + n[i]]))


def body(D, b, w=.25):
    """세로 띠마다 (위에서 아래) 나눠 본 거리의 중앙: 박스 위 절반의 무리 중 가장 큰 것"""
    v = patch(D, b, (.15, .85), (.02, .50))
    if v.size < 5: return None
    s = np.sort(v); n = np.searchsorted(s, s + w) - np.arange(len(s)); i = int(n.argmax()); return float(np.median(s[i:i + n[i]]))


WAYS = dict(now=now, median=median, upper=upper, peak=peak, body=body)


def to_map(z, b, d):
    fx, fy, cx, cy = z["k"]; h, w = z["depth"].shape; s, t = w / 320, h / 240; u, v = .5 * (b[0] + b[2]) * s, (b[1] + .45 * (b[3] - b[1])) * t; p = np.array([(u - cx) * d / fx, (v - cy) * d / fy, d]); tx, ty, tz, x, y, q, o = z["tf"]
    R = np.array([[1 - 2 * (y * y + q * q), 2 * (x * y - q * o), 2 * (x * q + y * o)], [2 * (x * y + q * o), 1 - 2 * (x * x + q * q), 2 * (y * q - x * o)], [2 * (x * q - y * o), 2 * (y * q + x * o), 1 - 2 * (x * x + y * y)]]); m = R @ p; return m[0] + tx, m[1] + ty, m[2] + tz


def person(q):
    v = q.split(","); x, y, w = (float(k) for k in v[:3]); return x, y, w, (v[3] if len(v) > 3 else "stand")


def off(p, x, y):
    """사람까지 거리. 누운 사람은 몸 (발에서 1.6 m) 어디든 맞은 것으로, 몸 중심까지 거리도 함께"""
    a, b, w, s = p; t = math.radians(w); u = {"side": (math.cos(t), math.sin(t)), "prone": (math.sin(t), -math.cos(t))}.get(s, (0, 0)); k = np.linspace(0, 1.6, 17) if s != "stand" else np.zeros(1); return float(np.hypot(a + k * u[0] - x, b + k * u[1] - y).min())


def rows(a):
    ppl, run = a.rsplit("=", 1); P = [person(q) for q in ppl.split(";")]; out = []
    for f in sorted((Path(run) / "depth").glob("*.npz")):
        z = np.load(f)
        for b in z["box"]:
            r = {}
            for n, g in WAYS.items():
                d = g(z["depth"].astype(float), b)
                if d is None: break
                x, y, _ = to_map(z, b, d); e = [off(p, x, y) for p in P]; r[n] = (min(e), int(np.argmin(e)), d, x, y)
            else: out.append(dict(run=Path(run).name, t=float(f.stem), box=b, conf=float(b[4]), file=f, r=r, P=P))
    return out


if __name__ == "__main__":
    A = [q for a in sys.argv[1:] for q in rows(a)]; G = [q for q in A if min(v[0] for v in q["r"].values()) < 2]; print(f"박스 {len(A)}개, 사람으로 볼 수 있는 것 (어느 방법으로든 2 m 안) {len(G)}개\n| 방법 | 평균 [m] | 중앙 | 90% | 0.5 m 넘음 | 1 m 넘음 |\n|---|---|---|---|---|---|")
    for n in WAYS: e = np.array([q["r"][n][0] for q in G]); print(f"| {n} | {e.mean():.2f} | {np.median(e):.2f} | {np.percentile(e, 90):.2f} | {np.mean(e > .5):.0%} | {np.mean(e > 1):.0%} |")
    for s in ("stand", "side", "prone"):
        g = [q for q in G if q["P"][q["r"]["now"][1]][3] == s]
        if g: print(s, len(g), {n: round(float(np.mean([q["r"][n][0] for q in g])), 2) for n in WAYS})
