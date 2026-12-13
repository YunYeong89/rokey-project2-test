#!/usr/bin/env python3
"""프레임마다의 사람 좌표 오차를 앞뒤 (거리) 와 옆으로 나눈다 (작업 13, 17).  pos_error.py "<사람>"=<run> …
yolo.csv 의 at (계산한 좌표) 을 같은 시각 로봇 자리 (trace.csv 의 정답) 와 비교. 앞뒤 + = 실제보다 멀리 봄, - = 가깝게 봄. 정답에서 2 m 넘게 떨어진 것은 잘못 본 것으로 따로 센다"""
import csv, math, sys
from pathlib import Path
import numpy as np


def rows(ppl, run):
    P = [tuple(float(v) for v in q.split(",")[:2]) for q in ppl.split(";")]; T = np.array([[float(q[k]) for k in ("t", "x", "y")] for q in csv.DictReader(open(Path(run) / "trace.csv")) if q["robot"] == "robot1"]); out = []
    for q in csv.DictReader(open(Path(run) / "yolo.csv")):
        if q["kind"] != "at": continue
        t, a, b = float(q["t"]), float(q["a"]), float(q["b"]); i = min(len(T) - 1, np.searchsorted(T[:, 0], t)); rx, ry = T[i, 1:]
        k = min(range(len(P)), key=lambda k: math.dist(P[k], (a, b))); D = math.dist(P[k], (rx, ry)); u = ((P[k][0] - rx) / D, (P[k][1] - ry) / D); e = (a - P[k][0], b - P[k][1]); out.append(dict(run=Path(run).name, t=t, person=k + 1, dist=D, err=math.hypot(*e), along=e[0] * u[0] + e[1] * u[1], side=-e[0] * u[1] + e[1] * u[0], conf=float(q["conf"])))
    return out


if __name__ == "__main__":
    print("| 주행 | 본 프레임 | 잘못 본 프레임 | 가장 멀리서 본 거리 | 평균 오차 | 앞뒤 (중앙) | 옆 크기 (중앙) |\n|---|---|---|---|---|---|---|")
    for a in sys.argv[1:]:
        p, r = a.rsplit("=", 1); R = rows(p, r); g = [q for q in R if q["err"] < 2]
        if g: print(f"| {Path(r).name} | {len(g)} | {len(R) - len(g)} | {max(q['dist'] for q in g):.1f} | {np.mean([q['err'] for q in g]):.2f} | {np.median([q['along'] for q in g]):+.2f} | {np.median([abs(q['side']) for q in g]):.2f} |")
