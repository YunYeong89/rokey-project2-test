"""F: 2D 라이다 한 바퀴 → 사람 크기 덩어리 후보. 높이 0.47 m 한 줄뿐이라 폭 · 모양 (둥근 정도) · 둘레가 비었는지만 본다 (높이는 잴 수 없다)."""
import math
import numpy as np


def blobs(r, a0, da, rmax=5.0, gap=0.18, wmin=0.08, wmax=0.75, free=0.35):
    """거리 배열 → [(x, y, 폭)] 로봇 좌표. 이웃 점이 gap 넘게 떨어지면 다른 덩어리. 양옆 배경이 free 넘게 뒤에 있어야 '따로 선 것' 이다. 0.5 m 안의 두 조각 (다리 둘) 은 하나로"""
    r = np.asarray(r, float); n = len(r); ok = np.isfinite(r) & (r > .3); R = np.where(ok, r, 99.0); a = a0 + np.arange(n) * da; P = np.stack((R * np.cos(a), R * np.sin(a)), 1)
    cut = np.hypot(*(P - np.roll(P, 1, 0)).T) > np.maximum(gap, 2.5 * R * da); s = np.flatnonzero(cut); out = []
    if len(s) < 2: return []
    for i, b in enumerate(s):
        e = s[(i + 1) % len(s)]; k = np.arange(b, e if e > b else e + n) % n; d = R[k]
        if len(k) < 3 or d.min() > rmax: continue
        w = float(np.hypot(*(P[k[-1]] - P[k[0]]))); L, Q = R[(b - 1) % n], R[e % n]
        if w <= wmax and L > d[0] + free and Q > d[-1] + free: out.append([*P[k].mean(0), w])
    done = []
    while out:
        c = out.pop(0); near = [o for o in out if math.hypot(o[0] - c[0], o[1] - c[1]) < .5]
        for o in near: out.remove(o); c = [(c[0] + o[0]) / 2, (c[1] + o[1]) / 2, math.hypot(o[0] - c[0], o[1] - c[1]) + (c[2] + o[2]) / 2]
        if wmin <= c[2] <= wmax: done.append(tuple(c))
    return done
