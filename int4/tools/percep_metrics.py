#!/usr/bin/env python3
"""E35 채점: percep_metrics.py [--json out.json] <run폴더>...   (metrics.py 의 정의 그대로 + 여러 카메라 · 멈춤 · 제자리 회전 · 비용 · 안전)
멈춤 = 탐색 중 (관제 · 지원 대기로 쉬는 때 제외) robot1 속도 0.05 m/s 미만이 0.5초 이상. 선 명령 (hold) = 탐색 중 전진 · 옆 명령이 0.05 m/s 미만인 구간 (0.5초 이상). 제자리 회전 (spin) = 그중 몸이 20도 넘게 돈 것 (돌 때는 발을 옮겨 몸 속도가 0.05 를 넘기 때문에 속도로는 안 잡힌다)
지나침 = 사람 3 m 안 (벽에 안 가림) 에 들어와 나갈 때까지 YOLO 박스 · 좌표가 한 번도 안 맞은 것. 옆 = 들어온 동안 사람 방향이 정면 45도 안에 한 번도 안 들어온 것은 따로 센다
카메라 탐색 = 그 순간 추론한 카메라의 실제 시야 (yolo.csv 의 frame) 로 본 기준 면적 비율"""
import csv, json, math, re, sys
from pathlib import Path
import numpy as np
sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1])]
import metrics as M, camrig as C                       # noqa: E402,E401
VIEW = {"front": (0, 60), "left": (50, 60), "right": (-50, 60), "v_front": (0, 60), "v_left": (120, 60), "v_right": (-120, 60), "fish": (0, 180)}; wr = lambda a: math.atan2(math.sin(a), math.cos(a)); ang = lambda d: (d + 180) % 360 - 180  # noqa: E731


def spans(on, t, least):
    """True 인 구간 [(시작, 끝)] 가운데 least 초 이상"""
    out = []; b = None
    for k, v in enumerate([*on, False]):
        if v and b is None: b = k
        elif not v and b is not None:
            if t[k - 1] - t[b] >= least: out.append((b, k - 1))
            b = None
    return out


def analyse(run):
    run = Path(run).expanduser(); R = M.Ref(); P = [M.body(p) for p in (run / "people.txt").read_text().strip().split(";")]; rows = list(csv.DictReader(open(run / "trace.csv"))); A = lambda n: np.array([[float(q[k]) for k in ("wall", "t", "x", "y", "yaw", "vx", "vy", "falls", "up", "cmd_vx", "cmd_vy")] for q in rows if q["robot"] == n])  # noqa: E731
    T, T2 = A("robot1"), A("robot2"); t0, t1, sim, nav = M.mission(run, T); K = T[(T[:, 1] >= t0) & (T[:, 1] <= t1)]; Y = list(csv.DictReader(open(run / "yolo.csv"))); pose = lambda t: T[min(len(T) - 1, np.searchsorted(T[:, 1], t))]  # noqa: E731
    sw = [(sim(float(w)), s == "재개") for w, s in re.findall(r"\[(\d+\.\d+)\][^\n]*탐색 (재개|멈춤)", (run / "controller.log").read_text(errors="ignore"))]; act = np.zeros(len(K), bool)
    for (a, on), b in zip(sw, [q[0] for q in sw[1:]] + [1e9]): act |= on & (K[:, 1] >= a) & (K[:, 1] < b)
    v = np.hypot(np.gradient(K[:, 2], K[:, 1]), np.gradient(K[:, 3], K[:, 1])); v = np.convolve(v, np.ones(3) / 3, "same"); S = spans((v < .05) & act, K[:, 1], .5); yaw = np.unwrap(K[:, 4]); hold = spans((np.hypot(K[:, 9], K[:, 10]) < .05) & act, K[:, 1], .5); spin = [s for s in hold if np.ptp(yaw[s[0]:s[1] + 1]) > math.radians(20)]
    at = [(float(q["t"]), np.array([float(q["a"]), float(q["b"])]), int(q["c"]), int(q["d"])) for q in Y if q["kind"] == "at"]; box = [(float(q["t"]), float(q["b0"]), float(q["b1"])) for q in Y if q["kind"] == "box"]; fr = [(float(q["t"]), q["cam"], float(q["b0"] or 0)) for q in Y if q["kind"] == "frame"]
    conf = [(t, p) for t, p, _, d in at if d]; V = []

    def caught(g, a, b):
        if any(a <= t <= b and M.dist(g, p) < 1.2 for t, p, _, _ in at): return True
        for t, b0, b1 in box:          # 박스는 잡았는데 거리가 틀린 것도, 방향이 맞으면 잡은 것
            if a <= t <= b:
                p = pose(t)
                for e in (g["a"], g["c"], g["a"] + g["u"]):
                    w = math.degrees(wr(math.atan2(e[1] - p[3], e[0] - p[2]) - p[4])); lo, hi = min(0, ang(b1 - b0)), max(0, ang(b1 - b0))
                    if M.dist(g, p[2:4]) < 7 and R.los(p[2:4], e) and lo - 6 <= ang(w - b0) <= hi + 6: return True
        return False
    for n, g in enumerate(P):
        inn = None; B = []
        for w in [*K, None]:
            near = w is not None and M.dist(g, w[2:4]) < M.NEAR and (R.los(w[2:4], g["a"]) or bool(g["u"].any()) and R.los(w[2:4], g["c"]))
            if near: inn = w if inn is None else inn; last = w; B.append(abs(math.degrees(wr(math.atan2(g["c"][1] - w[3], g["c"][0] - w[2]) - w[4]))))
            elif inn is not None and (w is None or w[1] - last[1] > 2.0):
                a, b = inn[1], last[1]
                if b - a >= .5: V.append(dict(person=n + 1, t=round(a - t0, 1), dur=round(b - a, 1), min_bearing=round(min(B)), known=any(t < a - .1 and M.dist(g, p) < 1.5 for t, p in conf), caught=caught(g, a - .1, b + .1)))
                inn = None; B = []
    first = [min([t - t0 for t, p in conf if M.dist(g, p) < 1.5], default=None) for g in P]; ok = [f for f in first if f is not None]
    sub = [np.array([float(a), float(b)]) for a, b in re.findall(r"후보 \d+ \((-?[\d.]+), (-?[\d.]+)\) 신뢰도", (run / "bridge.log").read_text(errors="ignore"))]; err = [min(M.dist(g, q) for g in P) for q in sub]; good = [e for e in err if e < 1.2]
    m = np.zeros(R.wall.shape, bool); cc = []
    for t, c, pan in fr:
        if t0 <= t <= t1: p = pose(t); o, h = VIEW[c]; R.see(m, p[2], p[3], p[4] + math.radians(o + pan), h); cc.append((t - t0, (m & R.area).sum() / R.n))
    pf = [q for q in csv.DictReader(open(run / "perf.csv")) if t0 <= float(q["sim"]) <= t1]; f = lambda k: np.array([float(q[k]) for q in pf] or [np.nan])  # noqa: E731
    d2 = np.hypot(K[:, 2] - np.interp(K[:, 1], T2[:, 1], T2[:, 2]), K[:, 3] - np.interp(K[:, 1], T2[:, 1], T2[:, 3])); side = [q for q in V if q["min_bearing"] > 45]; hz = {c: round(sum(q[1] == c and t0 <= q[0] <= t1 for q in fr) / max(t1 - t0, 1), 2) for c in dict.fromkeys(q[1] for q in fr)}
    return dict(run=run.name, kind=(run / "percep.txt").read_text(), done="임무 종료" in nav, mission_s=round(t1 - t0), entries=len(V), passed=sum(not q["caught"] for q in V), side=len(side), side_passed=sum(not q["caught"] for q in side), new=sum(not q["known"] for q in V), new_passed=sum(not q["known"] and not q["caught"] for q in V),
                stops=len(S), stop_s=round(sum(K[b, 1] - K[a, 1] for a, b in S), 1), holds=len(hold), hold_s=round(sum(K[b, 1] - K[a, 1] for a, b in hold), 1), spins=len(spin), active_s=round(float(act.sum() * np.median(np.diff(K[:, 1]))), 1), found=len(ok), people=len(P), wrong=sum(e >= 1.2 for e in err), first_s=round(min(ok)) if ok else None, last_s=round(max(ok)) if ok else None, err_m=round(float(np.mean(good)), 2) if good else None,
                cam=round(cc[-1][1], 3) if cc else 0, cam_t90=next((round(t) for t, q in cc if q >= .9), None), dist_m=round(float(np.hypot(*np.diff(K[::5, 2:4], axis=0).T).sum()), 1), rtf=round(float(f("rtf").mean()), 3), rtf_min=round(float(f("rtf").min()), 2), gpu=round(float(f("gpu_util").mean())), mem_gb=round(float(f("gpu_mem_mb").mean()) / 1024, 1), hz=hz,
                falls=int(K[-1, 7] - K[0, 7]), falls2=int(T2[-1, 7] - T2[0, 7]), stuck=(run / "controller.log").read_text(errors="ignore").count("Stuck 4.5s"), min_d=round(float(d2.min()), 2), visits=V)


if __name__ == "__main__":
    a = sys.argv[1:]; out = None
    if "--json" in a: k = a.index("--json"); out = a[k + 1]; del a[k:k + 2]
    J = []
    for r in a:
        try: J.append(analyse(r)); q = {k: v for k, v in J[-1].items() if k != "visits"}; print(json.dumps(q, ensure_ascii=False))
        except Exception as e: print(r, "!!", repr(e))
    if out: Path(out).write_text(json.dumps(J, ensure_ascii=False, indent=1, default=float))
