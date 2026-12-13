#!/usr/bin/env python3
"""씨앗 하나로 사람 자리 · 자세와 두 로봇의 출발 자리를 정한다. 같은 씨앗이면 늘 같다. run.py --seed N, launch seed:=N 이 쓴다.

    python3 int4/scenario.py 1 2 3      배치를 보여 주기만 한다
고르는 곳: 기준 지도 (tools/ref_area.npz) 에서 탐색 범위 안, robot1 이 갈 수 있는 빈 바닥. 낮은 잔해 위는 뺀다
  로봇: 벽 · 가구에서 0.6 m 넘게, 두 로봇 사이 2 m 넘게.  사람 3명: 벽에서 0.5 m 넘게 (누우면 몸 전체가 0.35 m 넘게), 서로 2.5 m, 로봇 출발 자리와 기지에서 2 m 넘게. 자세는 서기 · 옆 · 엎드림 중 무작위
기지는 정해진 자리 그대로다 (robot1 (3.4, 1.25), robot2 (8.0, -1.6)). 출발 자리만 바뀌고 임무가 끝나면 기지로 간다"""
import math, sys
from pathlib import Path
import numpy as np

HOME = [(3.4, 1.25), (8.0, -1.6)]          # 기지 위에 사람이 있으면 돌아가 설 수 없다


def scenario(seed, n=3):
    import cv2
    z = np.load(Path(__file__).resolve().parent / "tools" / "ref_area.npz"); ox, oy, res = float(z["ox"]), float(z["oy"]), float(z["res"]); d = cv2.distanceTransform((~z["wall"] & z["known"] & ~z["low"]).astype(np.uint8), cv2.DIST_L2, 5) * res
    r = np.random.default_rng(int(seed)); at = lambda a, b: d[min(d.shape[0] - 1, max(0, int((b - oy) / res))), min(d.shape[1] - 1, max(0, int((a - ox) / res)))]  # noqa: E731

    def pick(gap, far):
        I = np.argwhere(z["area"] & (d > gap))
        while True:
            i, j = I[r.integers(len(I))]; a, b = ox + (j + .5) * res, oy + (i + .5) * res
            if all(math.hypot(a - p, b - q) > s for p, q, s in far): return round(a, 2), round(b, 2)
    R = [pick(0.6, [])]; R.append(pick(0.6, [(*R[0], 2.0)])); yaw = [int(r.integers(0, 360)) for _ in R]; far = [(*q, 2.0) for q in R + HOME]; P = []
    while len(P) < n:
        a, b = pick(0.5, far); w = int(r.integers(0, 360)); pose = ("stand", "side", "prone")[r.integers(3)]; t = math.radians(w); u = {"side": (math.cos(t), math.sin(t)), "prone": (math.sin(t), -math.cos(t))}.get(pose, (0, 0))
        if all(at(a + k * u[0], b + k * u[1]) > 0.35 for k in np.linspace(0, 1.6, 9)) and all(math.hypot(a + k * u[0] - q[0], b + k * u[1] - q[1]) > 1.2 for q in R + HOME for k in (0, .8, 1.6)): P.append(f"{a},{b},{w},{pose}"); far.append((a, b, 2.5))
    return ";".join(P), ";".join(f"{a},{b},{w}" for (a, b), w in zip(R, yaw))


if __name__ == "__main__":
    for s in sys.argv[1:]: p, r = scenario(s); print(f"{s}|{p}|{r}")
