#!/usr/bin/env python3
"""YOLO 정량 평가 (작업 16): 기본 yolo11n 과 미세조정을 같은 그림, 같은 imgsz · confidence 로.

    eval_yolo.py <gen_val.py 가 만든 폴더> [--imgsz 640] [--conf 0.35]
정밀도 · 재현율: confidence 이상, IoU 0.5.  mAP: confidence 0.001 부터 101점 보간 (COCO 방식), ultralytics 의 val 과 대조
자세 · 거리 · 밝기별: 그 조건의 사람만 정답으로 세고, 다른 사람에 맞은 박스는 세지 않는다 (맞는 사람이 없는 박스는 모두 오탐으로)"""
import argparse, json
from pathlib import Path
import cv2, numpy as np
from ultralytics import YOLO

ap = argparse.ArgumentParser(); ap.add_argument("dir"); ap.add_argument("--imgsz", type=int, default=640); ap.add_argument("--conf", type=float, default=0.35); A = ap.parse_args()
D = Path(A.dir); R = Path(__file__).resolve().parents[2]; META = json.loads((D / "meta.json").read_text()); TH = np.arange(.5, .96, .05); W = {"기본 yolo11n": R / "yolo11n.pt", "미세조정": R / "isaacpjt/models/go2_person_yolo11n.pt"}


def iou(a, b):
    if not len(a) or not len(b): return np.zeros((len(a), len(b)))
    a, b = np.asarray(a)[:, None], np.asarray(b)[None]; w = (np.minimum(a[..., 2], b[..., 2]) - np.maximum(a[..., 0], b[..., 0])).clip(0); h = (np.minimum(a[..., 3], b[..., 3]) - np.maximum(a[..., 1], b[..., 1])).clip(0); i = w * h
    return i / ((a[..., 2] - a[..., 0]) * (a[..., 3] - a[..., 1]) + (b[..., 2] - b[..., 0]) * (b[..., 3] - b[..., 1]) - i + 1e-9)


def ap_(S, n):
    if not n: return None
    S = sorted(S, reverse=True); tp = np.cumsum([s[1] for s in S]); r = tp / n; p = tp / np.arange(1, len(S) + 1) if len(S) else np.array([]); p = np.maximum.accumulate(p[::-1])[::-1] if len(p) else p
    return float(np.mean([p[np.searchsorted(r, q)] if len(r) and r[-1] >= q else 0.0 for q in np.linspace(0, 1, 101)]))


def score(P, keep):
    """P: 그림마다 (박스, 점수, 정답). keep(정답) = 이 조건에 드는 사람"""
    n = sum(keep(g) for _, _, G in P for g in G); L = {t: [] for t in range(len(TH))}; tp = fp = 0
    for B, C, G in P:
        M = iou(B, [g["box"] for g in G]); o = np.argsort(-np.asarray(C)) if len(C) else []
        for k, t in enumerate(TH):
            used = set()
            for i in o:
                c = [(M[i, j], j) for j in range(len(G)) if j not in used and M[i, j] >= t]; m = max([q for q in c if keep(G[q[1]])] or c, default=None)
                if m: used.add(m[1])
                if m and not keep(G[m[1]]): continue
                L[k].append((C[i], bool(m)))
                if k == 0 and C[i] >= A.conf: tp += bool(m); fp += not m
    a = [ap_(L[k], n) for k in range(len(TH))]; return dict(n=n, precision=tp / max(1, tp + fp), recall=tp / n if n else None, fp=fp, mAP50=a[0], mAP5095=float(np.mean(a)) if n else None)


GROUP = {"전체": lambda g: True, "서기": lambda g: g.get("pose") == "stand", "옆으로 누움": lambda g: g.get("pose") == "side", "엎드림 · 바로 누움": lambda g: g.get("pose") == "prone", "3 m 안": lambda g: g.get("dist", 9) < 3, "3 ~ 5 m": lambda g: 3 <= g.get("dist", 9) < 5, "5 m 넘음": lambda g: g.get("dist", 0) >= 5, "거의 검정 (박스 밝기 10 아래)": lambda g: g["lum"] < 10, "어두움 (10 ~ 25)": lambda g: 10 <= g["lum"] < 25, "밝음 (25 넘음)": lambda g: g["lum"] >= 25}
for q in META:          # 가림 비율은 렌더러가 주지 않아 (-1) 쓰지 못한다. 대신 박스 안 밝기 (0 ~ 255)
    im = cv2.imread(str(D / "images/val" / q["image"]), 0)
    for g in q["boxes"]: x0, y0, x1, y1 = (int(v) for v in g["box"]); g["lum"] = float(im[y0:y1 + 1, x0:x1 + 1].mean())
out = {}
for name, w in W.items():
    m = YOLO(str(w)); P = []
    for q in META:
        im = cv2.imread(str(D / "images/val" / q["image"])); r = m.predict(im, device="cpu", imgsz=A.imgsz, classes=[0], conf=0.001, iou=0.7, max_det=100, verbose=False)[0].boxes; P.append((r.xyxy.tolist(), r.conf.tolist(), [g for g in q["boxes"]]))
        bad = [b for b, c in zip(r.xyxy.tolist(), r.conf.tolist()) if c >= A.conf and not (iou([b], [g["box"] for g in q["boxes"]]) >= .3).any()]
        if bad:
            for b in bad: cv2.rectangle(im, tuple(map(int, b[:2])), tuple(map(int, b[2:])), (0, 0, 255), 2)
            for g in q["boxes"]: cv2.rectangle(im, tuple(map(int, g["box"][:2])), tuple(map(int, g["box"][2:])), (0, 200, 0), 1)
            F = D / ("false_" + ("base" if "기본" in name else "ft")); F.mkdir(exist_ok=True); cv2.imwrite(str(F / q["image"]), im)
    out[name] = {k: score(P, f) for k, f in GROUP.items()}; v = m.val(data=str(D / "data.yaml"), imgsz=A.imgsz, classes=[0], device="cpu", verbose=False, plots=False, project=str(D / "ul"), name="v", exist_ok=True); out[name]["ultralytics"] = dict(mAP50=float(v.box.map50), mAP5095=float(v.box.map), precision=float(v.box.mp), recall=float(v.box.mr))
print(f"그림 {len(META)}장, imgsz {A.imgsz}, confidence {A.conf}\n| 조건 | 사람 수 | " + " | ".join(f"{n} 정밀도 / 재현율 / mAP50 / mAP50-95" for n in W) + " |\n|---|---|" + "---|" * len(W))
f = lambda x: "-" if x is None else f"{x:.2f}"  # noqa: E731
for k in GROUP: print(f"| {k} | {out['미세조정'][k]['n']} | " + " | ".join(" / ".join(f(out[n][k][q]) for q in ("precision", "recall", "mAP50", "mAP5095")) for n in W) + " |")
for n in W: print(n, "ultralytics 대조", {k: round(v, 3) for k, v in out[n]["ultralytics"].items()}, "오탐", out[n]["전체"]["fp"])
(D / f"result_{A.imgsz}.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
