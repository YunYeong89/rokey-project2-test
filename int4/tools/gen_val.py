"""YOLO 검증 그림 만들기 (작업 16). test1 의 generate_go2_person_dataset.py 를 고치지 않고 불러와, 사람 자리와 씨앗만 바꾸고 그림마다 자세 · 거리 · 가림을 함께 적는다.

    ~/isaacsim/python.sh int4/tools/gen_val.py <test1 생성기 경로> <나갈 폴더> [장수] [씨앗]
학습 때: 씨앗 42 (생성기 기본값), 자리 (0.0, 0.8) (5.5, 3.2) (-4.0, -0.5).  여기: 씨앗 20261214, 아래 자리 (학습 자리에서 2 m 넘게)
환경 변수 EMPTY=1: 사람을 하나도 두지 않고, 학습 자리 3곳과 새 자리 8곳을 본다 (배경을 사람으로 보는지)
자세 이름은 우리 것으로 바꿔 적는다: 생성기의 side (X 로 90도) = 엎드림 / 바로 누움 → prone, back · prone (Y 로 90도) = 옆으로 누움 → side"""
import json, os, runpy, sys
from pathlib import Path

SPOTS = ((-7.0, 3.4), (-9.8, -0.8), (-1.6, -1.4), (2.6, -1.2), (6.9, 5.6), (7.6, 0.6), (4.6, 7.4), (2.4, 4.9))
TRAIN = ((0.0, 0.8), (5.5, 3.2), (-4.0, -0.5)); EMPTY = os.environ.get('EMPTY') == '1'
if EMPTY: SPOTS = TRAIN * 3 + SPOTS          # 학습 자리와 새 자리가 거의 반반
src, out, count, seed = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), sys.argv[3] if len(sys.argv) > 3 else "300", sys.argv[4] if len(sys.argv) > 4 else "20261214"; root = Path(__file__).resolve().parents[2]; code = src.read_text()


def sub(a, b):
    global code
    assert code.count(a) == 1, (code.count(a), a[:60]); code = code.replace(a, b)


sub('PERSON_SPOTS = ((0.0, 0.8), (5.5, 3.2), (-4.0, -0.5))', f'PERSON_SPOTS = {SPOTS}\nMETA = []')
sub('SCENE_PATH = SCRIPT_DIR.parent / "scenes" / "hospital_fire_disaster.usd"', f'SCENE_PATH = Path({str(root / "isaacpjt/scenes/hospital_fire_disaster.usd")!r})')
if EMPTY: sub('visible_count = randomizer.choices((1, 2, 3), weights=(0.55, 0.3, 0.15))[0]', 'visible_count = 0')
sub('                actor["rotate_z"].Set(randomizer.uniform(-180.0, 180.0))\n', '                actor["rotate_z"].Set(randomizer.uniform(-180.0, 180.0)); actor["meta"] = dict(pose={"standing": "stand", "side": "prone"}.get(pose, "side"), dist=math.hypot(x - cam_x, y - cam_y))\n')
sub('            for _ in range(3):\n                app.update()\n', '            META.append(dict(actors=[a["meta"] if i < visible_count else None for i, a in enumerate(actors)], light=float(camera_light_intensity.Get()), spot=[target_x, target_y], cam=[cam_x, cam_y]))\n            for _ in range(3):\n                app.update()\n')
conv = '''
def convert_replicator_output(raw_dir, dataset_dir, seed):
    """섞지도 나누지도 않고 그대로: images/val, labels/val, meta.json (박스마다 자세 · 거리 · 가려진 비율)"""
    I, T = dataset_dir / "images" / "val", dataset_dir / "labels" / "val"; I.mkdir(parents=True); T.mkdir(parents=True); out = []; nb = 0
    boxes = sorted(p for p in raw_dir.rglob("bounding_box_2d_tight_*.npy"))
    for k, p in enumerate(boxes):
        fid = p.stem.removeprefix("bounding_box_2d_tight_"); img = next(raw_dir.rglob(f"rgb_{fid}.png")); lab = json.loads(p.with_name(f"bounding_box_2d_tight_labels_{fid}.json").read_text()); pp = p.with_name(f"bounding_box_2d_tight_prim_paths_{fid}.json"); paths = json.loads(pp.read_text()) if pp.exists() else []; L = []; B = []
        for n, r in enumerate(np.load(p, allow_pickle=True)):
            c = lab.get(str(int(r["semanticId"])), {}); c = c.get("class", "") if isinstance(c, dict) else c
            if not _label_is_person(c): continue
            x0, y0, x1, y1 = max(0, float(r["x_min"])), max(0, float(r["y_min"])), min(320, float(r["x_max"])), min(240, float(r["y_max"]))
            if x1 <= x0 or y1 <= y0: continue
            a = next((i for i in range(3) if n < len(paths) and f"Actor_{i}" in str(paths[n])), None); m = META[int(fid)]["actors"][a] if a is not None else None
            L.append(f"0 {(x0 + x1) / 640:.6f} {(y0 + y1) / 480:.6f} {(x1 - x0) / 320:.6f} {(y1 - y0) / 240:.6f}"); B.append(dict(box=[x0, y0, x1, y1], occ=float(r["occlusionRatio"]) if "occlusionRatio" in r.dtype.names else None, **(m or {})))
        shutil.copy2(img, I / f"{k:05d}.png"); (T / f"{k:05d}.txt").write_text("\\n".join(L) + ("\\n" if L else "")); out.append(dict(image=f"{k:05d}.png", frame=int(fid), boxes=B, light=META[int(fid)]["light"], spot=META[int(fid)]["spot"])); nb += len(B)
    (dataset_dir / "meta.json").write_text(json.dumps(out)); (dataset_dir / "data.yaml").write_text(f"path: {dataset_dir}\\ntrain: images/val\\nval: images/val\\nnames:\\n  0: person\\n"); return sum(bool(o["boxes"]) for o in out), nb


def main() -> int:'''
sub('\ndef main() -> int:', conv); tmp = out.parent / "gen_val_patched.py"; tmp.parent.mkdir(parents=True, exist_ok=True); tmp.write_text(code); sys.argv = [str(tmp), "--count", count, "--seed", seed, "--output", str(out)]
try: runpy.run_path(str(tmp), run_name="__main__")
except SystemExit as e: sys.exit(e.code)
