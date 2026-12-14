"""② 오프라인 채점: A (앞 120도) · C1 (어안 그대로) · C2 (편 세 장) 의 YOLO 재현율, F (라이다 덩어리) 의 정밀도 · 재현율. ~/yolo_venv/bin/python percep_offline.py <shots 폴더> <가중치>
맞힘 = 사람 몸의 점 셋 가운데 하나라도 들어 있는 상자 (상자는 15% 넓힘). 정답은 장면에 놓은 자리. SKIP: 긴 의자 밑에 들어가 가려진 사람 (배치 잘못) 은 채점하지 않는다"""
import json, math, sys, time
from collections import defaultdict
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); import camrig as C; from people_lidar import blobs  # noqa: E402,E401,E702
from ultralytics import YOLO  # noqa: E402
D = Path(sys.argv[1]); Y = YOLO(sys.argv[2]); SKIP = {5}; S = [q for q in json.loads((D / "shots.json").read_text()) if q["who"] not in SKIP]; B = json.loads((D / "body.json").read_text()); Z0 = .38; maps = [C.lut(C.FISH, v)[:2] for v in C.VIEWS]; T = defaultdict(list); tm = defaultdict(list)


def yolo(im, tag): t = time.perf_counter(); r = Y.predict(im, device="cpu", imgsz=640, classes=[0], conf=.35, verbose=False)[0].boxes.xyxy.tolist(); tm[tag].append(time.perf_counter() - t); return r


def direction(s, cam, q):
    a = math.radians(s["yaw"]); dx, dy, dz = q[0] - s["x"], q[1] - s["y"], q[2] - Z0; return np.array([math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy, dz]) - np.array(cam.at)


def hit(s, cam, boxes, pts):
    """(화면에 들어온 점이 있나, 맞혔나)"""
    u, v, ok = cam.project(np.array([direction(s, cam, q) for q in pts])); got = any(x0 - .15 * (x1 - x0) <= a <= x1 + .15 * (x1 - x0) and y0 - .15 * (y1 - y0) <= b <= y1 + .15 * (y1 - y0) for a, b, k in zip(u, v, ok) if k for x0, y0, x1, y1 in boxes); return bool(ok.any()), got


for s in S:
    P = B[s["who"]]["pts"]; k = (s["pose"], abs(s["off"]), s["dist"]); f = cv2.imread(str(D / f"{s['n']:04d}_fish.png")); bA = yolo(cv2.imread(str(D / f"{s['n']:04d}_front.png")), "A"); v, g = hit(s, C.FRONT, bA, P); T["A"].append((*k, v, g)); v, g = hit(s, C.FISH, yolo(f, "C1"), P); T["C1"].append((*k, v, g)); any_ = False
    for cam, m in zip(C.VIEWS, maps): v, g = hit(s, cam, yolo(cv2.remap(f, *m, cv2.INTER_LINEAR), "C2"), P); any_ |= g
    T["C2"].append((*k, True, any_))
res = {}; R = lambda L: f"{sum(x[4] for x in L)}/{len(L)} ({100 * sum(x[4] for x in L) / max(len(L), 1):.0f}%)"  # noqa: E731
for m, L in T.items():
    res[m] = {"전체": R(L), **{p: R([x for x in L if x[0] == p]) for p in ("stand", "side", "prone")}, **{f"옆 {o}도": R([x for x in L if x[1] == o]) for o in (0, 25, 45, 55)}, **{f"{d} m": R([x for x in L if x[2] == d]) for d in (1.2, 2.0, 3.0, 4.5)}, **{f"{p} {'가운데' if c else '가장자리'}": R([x for x in L if x[0] == p and (x[1] < 40) == c]) for p in ("stand", "side", "prone") for c in (True, False)}, "한 장 ms": round(1000 * float(np.median(tm[m])), 1)}
ok = n = 0; rec = defaultdict(lambda: [0, 0]); ms = []
for s in S:
    if s["off"]: continue
    r = np.load(D / f"{s['n']:04d}_scan.npy"); t = time.perf_counter(); Q = blobs(r, -math.pi, math.pi / 360); ms.append(time.perf_counter() - t); a = math.radians(s["yaw"]); W = [(s["x"] + x * math.cos(a) - y * math.sin(a), s["y"] + x * math.sin(a) + y * math.cos(a)) for x, y, _ in Q]; near = lambda w, b: min(math.dist(w, q[:2]) for q in b["pts"]) < .6  # noqa: E731
    n += len(W); ok += sum(any(near(w, b) for b in B) for w in W); rec[s["pose"]][0] += any(near(w, B[s["who"]]) for w in W); rec[s["pose"]][1] += 1
res["F"] = {"정밀도": f"{ok}/{n} ({100 * ok / max(n, 1):.0f}%)", **{f"재현율 {p}": f"{a}/{b}" for p, (a, b) in rec.items()}, "계산 ms": round(1000 * float(np.median(ms)), 2)}
(D.parent / "offline.json").write_text(json.dumps(res, ensure_ascii=False, indent=1)); print(json.dumps(res, ensure_ascii=False, indent=1))
