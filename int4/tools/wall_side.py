#!/usr/bin/env python3
"""탐색 중 어느 쪽 벽을 끼고 갔나 (작업 14).  wall_side.py <run> …
로봇 왼쪽 · 오른쪽 (앞에서 60 ~ 120도) 으로 기준 지도 (ref_area.npz) 의 벽까지 거리를 재서, 2 m 안에서 더 가까운 쪽을 '끼고 있는 벽' 으로 본다.
새 쪽이 1.5초 넘게 이어지고 반대쪽보다 0.3 m 넘게 가까울 때만 바뀐 것으로 센다. 움직일 때 (0.2 m/s 넘게) 만 본다"""
import csv, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import metrics as M

z = np.load(Path(__file__).parent / "ref_area.npz"); W, ox, oy, res = z["wall"], float(z["ox"]), float(z["oy"]), float(z["res"]); S = np.arange(.1, 2.0, res)


def gap(x, y, a):
    j, i = ((x + S * math.cos(a) - ox) / res).astype(int), ((y + S * math.sin(a) - oy) / res).astype(int); ok = (i >= 0) & (j >= 0) & (i < W.shape[0]) & (j < W.shape[1]); h = W[i[ok], j[ok]]
    return S[ok][h.argmax()] if h.any() else 9.0


def sides(run):
    T = np.array([[float(q[k]) for k in ("wall", "t", "x", "y", "yaw")] for q in csv.DictReader(open(Path(run) / "trace.csv")) if q["robot"] == "robot1"]); t0, t1, *_ = M.mission(Path(run), T); T = T[(T[:, 1] >= t0) & (T[:, 1] <= t1)]
    cur = None; new = None; since = 0; n = 0; tm = {1: 0., -1: 0., 0: 0.}; last = T[0]
    for w in T[1:]:
        dt = w[1] - last[1]
        if dt < .19: continue
        v = math.dist(w[2:4], last[2:4]) / dt; last = w
        if v < .2: continue
        L, R = (min(gap(w[2], w[3], w[4] + s * math.radians(d)) for d in (60, 75, 90, 105, 120)) for s in (1, -1)); s = 0 if min(L, R) > 2 or abs(L - R) < .3 else 1 if L < R else -1; tm[s] += dt
        if s == 0 or s == cur: new = None; continue
        if new != s: new, since = s, w[1]
        elif w[1] - since > 1.5: n += cur is not None; cur = s; new = None
    a = sum(tm.values()) or 1; return dict(run=Path(run).name, changes=n, left=tm[1] / a, right=tm[-1] / a, none=tm[0] / a)


if __name__ == "__main__":
    print("| 주행 | 벽 쪽이 바뀐 횟수 | 왼쪽 벽 | 오른쪽 벽 | 벽 없음/비슷 |\n|---|---|---|---|---|")
    for r in sys.argv[1:]: q = sides(r); print(f"| {q['run']} | {q['changes']} | {q['left']:.0%} | {q['right']:.0%} | {q['none']:.0%} |")
