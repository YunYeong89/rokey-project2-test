#!/usr/bin/env python3
"""사람이 없는 그림 (gen_val.py EMPTY=1) 에서 잘못 잡는 비율: 학습 때 사람을 두었던 자리 3곳과 처음 보는 자리 8곳을 비교한다.  eval_empty.py <폴더> [confidence]"""
import json, sys
from pathlib import Path
import cv2
from ultralytics import YOLO
D = Path(sys.argv[1]); CF = float(sys.argv[2]) if len(sys.argv) > 2 else .35; R = Path(__file__).resolve().parents[2]; TRAIN = {(0.0, 0.8), (5.5, 3.2), (-4.0, -0.5)}; M = json.loads((D / "meta.json").read_text()); out = {}
for name, w in {"기본": R / "yolo11n.pt", "미세조정": R / "isaacpjt/models/go2_person_yolo11n.pt"}.items():
    m = YOLO(str(w)); c = {}
    for q in M:
        im = cv2.imread(str(D / "images/val" / q["image"])); r = m.predict(im, device="cpu", imgsz=640, classes=[0], conf=CF, verbose=False)[0].boxes; k = tuple(q["spot"]); a = c.setdefault(k, [0, 0, 0.0]); a[0] += 1; a[1] += len(r) > 0; a[2] = max([a[2], *r.conf.tolist()])
        if len(r):
            for b in r.xyxy.tolist(): cv2.rectangle(im, tuple(map(int, b[:2])), tuple(map(int, b[2:])), (0, 0, 255), 2)
            F = D / ("false_" + ("base" if name == "기본" else "ft")); F.mkdir(exist_ok=True); cv2.imwrite(str(F / f"{'train' if k in TRAIN else 'new'}_{q['image']}"), im)
    t = [sum(v[i] for k, v in c.items() if k in TRAIN) for i in (1, 0)]; n = [sum(v[i] for k, v in c.items() if k not in TRAIN) for i in (1, 0)]; out[name] = dict(train=t, new=n, spots={str(k): v for k, v in c.items()}); print(name, f"학습 자리 {t[0]}/{t[1]}  새 자리 {n[0]}/{n[1]}", {k: tuple(v[:2]) for k, v in c.items()})
(D / "result.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
