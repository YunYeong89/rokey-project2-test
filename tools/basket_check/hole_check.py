#!/usr/bin/env python3
"""봉투 빈칸 지도의 '막힌 칸' 원인 나누기 — 깊이 0(구멍) 때문인지, 실제 높이 때문인지 (세진 코드는 import 만)

  python3 hole_check.py --from out/<시각>_camera_only --joints J1..J6 --floor-z 40

세진 처리 (그대로 씀):
  vision/geometry.py:46-47   depth_to_base_points — 깊이 0 픽셀은 점이 안 됨 (버림)
  logic/basket.py:151        점이 하나도 없는 칸 = unknown (모르는 칸)
  logic/basket.py:153        칸 안 점의 50% 이상이 바닥 + OCCUPIED_HEIGHT(15mm) 보다 높으면 occupied (막힘)
  logic/basket.py:160        가장자리 WALL_MARGIN 칸은 막힘에서 뺌 (edge)
  logic/basket.py:162-163    물건에 가려진 모르는 칸(shadow) → 빈 바닥으로 봄
  logic/basket.py:199-202    height_grid: 막힘 = 높이, 빈칸 = 0, 모르는 칸 = NaN
  logic/basket.py:325-326    빈자리 찾기: 자리 안 NaN 개수를 세고, 받침 높이 계산에서는 0
  logic/basket.py:335        손가락 띠 검사: NaN → 0
  logic/basket.py:347        자리 안 모르는 칸 ≤ MAX_UNKNOWN_RATIO(10%) 일 때만
즉 깊이 0 은 '막힘'이 아니라 '모르는 칸'. 다만 바닥 픽셀이 구멍이고 같은 칸에 벽 · 테두리 점만 남으면 그 칸은 막힘이 됨
→ 이 도구는 각 칸의 '바닥 높이에서 본 자리'를 사진에 투영해 그 픽셀이 깊이 0 인 비율(hole)로 원인을 나눈다.

칸 분류 (그림 색)
  흰색    빈칸 (바닥 보임)            노랑   빈칸이지만 바닥 자리가 구멍 (hole ≥ 50%)
  빨강    막힘 — 높이 때문 (hole < 50%)  자홍   막힘 — 구멍 때문일 수 있음 (바닥 자리 hole ≥ 50%, 남은 점이 높음)
  검정    모르는 칸 (점 없음)          회색   벽 가장자리 여유 (WALL_MARGIN)
시험 (이 도구에서만): (a) 3장 깊이 합치기 (유효값 중앙값)  (b) 주변이 모두 바닥인 작은 구멍을 바닥 깊이로 채우기
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

import common

COLORS = {"free": (255, 255, 255), "free_hole": (80, 230, 255), "blocked_height": (40, 40, 230),
          "blocked_hole": (230, 60, 230), "unknown": (30, 30, 30), "edge": (170, 170, 170)}
NAMES = {"free": "free", "free_hole": "free, floor=hole", "blocked_height": "blocked: height",
         "blocked_hole": "blocked: hole", "unknown": "unknown (no pts)", "edge": "wall margin"}


# ------------------------------------------------------------ 깊이 손보기 (시험)
def merge_shots(depths):
    """(a) 여러 장의 유효 깊이 중앙값 (모두 0 이면 0)"""
    D = np.stack(depths).astype(float)
    D[D == 0] = np.nan
    with np.errstate(all="ignore"):
        m = np.nanmedian(D, axis=0)
    return np.nan_to_num(m, nan=0.0).astype(np.uint16)


def pixel_heights(depth, intr, posx, floor):
    """픽셀마다 바닥 위 높이 (mm, 깊이 0 은 NaN)"""
    from vision import geometry as G
    h, w = depth.shape
    vs, us = np.mgrid[0:h, 0:w]
    z = depth.astype(float)
    cam = np.stack([(us - intr["ppx"]) * z / intr["fx"], (vs - intr["ppy"]) * z / intr["fy"], z, np.ones_like(z)], -1)
    T = G.pose_matrix(posx) @ G._GRIPPER2CAM
    Z = (cam.reshape(-1, 4) @ T.T)[:, 2].reshape(h, w) - floor
    Z[depth == 0] = np.nan
    return Z


def fill_small_holes(depth, intr, posx, floor, max_area=1500, floor_tol=None, ring_px=3):
    """(b) 깊이 0 덩어리 중 넓이 ≤ max_area 픽셀이고, 둘레 ring_px 띠의 유효 픽셀이 모두 바닥(≤ floor_tol)이면 둘레 깊이 중앙값으로 채움"""
    from scipy import ndimage
    config = common.sejin_config()
    floor_tol = config.OCCUPIED_HEIGHT if floor_tol is None else floor_tol
    Z = pixel_heights(depth, intr, posx, floor)
    holes = depth == 0
    lab, n = ndimage.label(holes)
    sizes = ndimage.sum(holes, lab, range(1, n + 1))
    out = depth.copy()
    filled = filled_px = 0
    objs = ndimage.find_objects(lab)
    for k, sl in enumerate(objs, 1):
        if sizes[k - 1] > max_area:
            continue
        y0, y1 = max(sl[0].start - ring_px, 0), sl[0].stop + ring_px
        x0, x1 = max(sl[1].start - ring_px, 0), sl[1].stop + ring_px
        comp = lab[y0:y1, x0:x1] == k
        ring = ndimage.binary_dilation(comp, iterations=ring_px) & ~comp & ~holes[y0:y1, x0:x1]
        if ring.sum() < 4:
            continue
        zr = Z[y0:y1, x0:x1][ring]
        if np.all(np.abs(zr) <= floor_tol):
            out[y0:y1, x0:x1][comp] = int(np.median(depth[y0:y1, x0:x1][ring]))
            filled += 1
            filled_px += int(comp.sum())
    return out, {"holes": int(n), "filled": filled, "filled_px": filled_px}


# ------------------------------------------------------------ 지도 + 칸 분류
def project(points_xyz, intr, posx):
    from vision import geometry as G
    T = np.linalg.inv(G.pose_matrix(posx) @ G._GRIPPER2CAM)
    P = np.c_[points_xyz, np.ones(len(points_xyz))] @ T.T
    return P[:, 0] / P[:, 2] * intr["fx"] + intr["ppx"], P[:, 1] / P[:, 2] * intr["fy"] + intr["ppy"]


def classify(depth, intr, posx):
    """→ (BasketMap, 분류 배열 (nu, nv) str, hole 비율 배열)"""
    from logic.basket import BasketMap
    from vision import geometry as G
    bm = BasketMap(G.depth_to_base_points(depth, intr, posx), camera=G.camera_position(posx))
    h, w = depth.shape
    s = np.array([0.2, 0.5, 0.8])
    ii, jj, a, b = np.meshgrid(np.arange(bm.nu), np.arange(bm.nv), s, s, indexing="ij")
    uu = (ii + a) * bm.cell - bm.length / 2
    vv = (jj + b) * bm.cell - bm.width / 2
    x, y = bm._to_xy(uu.ravel(), vv.ravel())
    px, py = project(np.c_[x, y, np.full(x.size, bm.floor)], intr, posx)
    pxi, pyi = np.round(px).astype(int), np.round(py).astype(int)
    inimg = (pxi >= 0) & (pxi < w) & (pyi >= 0) & (pyi < h)
    zero = np.ones(px.size, bool)
    zero[inimg] = depth[pyi[inimg], pxi[inimg]] == 0
    hole = zero.reshape(bm.nu, bm.nv, 9).mean(-1)
    cat = np.full((bm.nu, bm.nv), "free", dtype=object)
    cat[hole >= 0.5] = "free_hole"
    cat[bm.occupied & (hole < 0.5)] = "blocked_height"
    cat[bm.occupied & (hole >= 0.5)] = "blocked_hole"
    cat[bm.unknown] = "unknown"
    cat[bm.edge] = "edge"
    return bm, cat, hole


def stats(bm, cat):
    from logic import pick_place as PP
    config = common.sejin_config()
    blocked = int(np.isin(cat, ["blocked_height", "blocked_hole"]).sum())
    out = {k: int((cat == k).sum()) for k in COLORS}
    out["blocked"] = blocked
    out["blocked_hole_pct"] = round(100 * out["blocked_hole"] / blocked, 1) if blocked else 0.0
    out["blocked_height_pct"] = round(100 * out["blocked_height"] / blocked, 1) if blocked else 0.0
    inner = ~bm.edge
    out["free_pct_inner"] = round(100 * float(np.isin(cat[inner], ["free", "free_hole"]).mean()), 1)
    free = np.isin(cat, ["free", "free_hole"])
    best = 0, 0
    for i in range(bm.nu):
        for j in range(bm.nv):
            for wd in range(1, bm.nu - i + 1):
                if not free[i:i + wd, j].all():
                    break
                hh = 1
                while j + hh <= bm.nv and free[i:i + wd, j:j + hh].all():
                    hh += 1
                hh -= 1
                if wd * hh > best[0] * best[1]:
                    best = (wd, hh)
    out["largest_free_mm"] = [best[0] * bm.cell, best[1] * bm.cell]
    pp = PP.PickPlace(None, None, None, PP.load_products())
    spots = {}
    for pid in ("cola", "cup_ramen", "pepero"):
        item, mode = pp.bag_ways(pid)[0]
        sp = None
        for lim in (config.CONTAINER_DEPTH, config.CONTAINER_MAX):
            bm.fill_limit = lim
            sp = bm.find_spot(item)
            if sp:
                break
        spots[pid] = None if sp is None else [round(sp.x, 1), round(sp.y, 1)]
    bm.fill_limit = config.CONTAINER_DEPTH
    out["spots"] = spots
    return out


def draw_map(bm, cat, title, px=10):
    import cv2
    img = np.full((bm.nv * px, bm.nu * px, 3), 255, np.uint8)
    for i in range(bm.nu):
        for j in range(bm.nv):
            cv2.rectangle(img, (i * px, j * px), ((i + 1) * px - 1, (j + 1) * px - 1), COLORS[cat[i, j]], -1)
    for i in range(0, bm.nu + 1, 2):
        cv2.line(img, (i * px, 0), (i * px, bm.nv * px), (225, 225, 225), 1)
    corners(img, [(0, 0), (bm.nu * px - 1, 0), (0, bm.nv * px - 1)])
    pad = np.full((70, img.shape[1], 3), 255, np.uint8)
    cv2.putText(pad, title, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(pad, "map: A->B = +u (bag long side), A->C = +v", (6, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1, cv2.LINE_AA)
    return np.vstack([pad, img])


def corners(img, pts):
    import cv2
    for (x, y), name, col in zip(pts, "ABC", ((0, 160, 0), (220, 0, 0), (0, 120, 255))):
        cv2.circle(img, (int(x), int(y)), 9, col, -1)
        cv2.putText(img, name, (int(x) + 10, int(y) + 18 if y < 30 else int(y) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2, cv2.LINE_AA)


def draw_photo(color, bm, cat, intr, posx):
    """사진 위에 칸 분류를 바닥 높이 자리로 투영 + A · B · C 모서리"""
    import cv2
    img = color.copy()
    over = img.copy()
    for i in range(bm.nu):
        for j in range(bm.nv):
            if cat[i, j] == "free":
                continue
            uv = np.array([[i, j], [i + 1, j], [i + 1, j + 1], [i, j + 1]], float) * bm.cell - [bm.length / 2, bm.width / 2]
            x, y = bm._to_xy(uv[:, 0], uv[:, 1])
            px, py = project(np.c_[x, y, np.full(4, bm.floor)], intr, posx)
            cv2.fillPoly(over, [np.c_[px, py].astype(np.int32)], COLORS[cat[i, j]])
    img = cv2.addWeighted(over, 0.55, img, 0.45, 0)
    uvc = np.array([[0, 0], [bm.nu, 0], [0, bm.nv]], float) * bm.cell - [bm.length / 2, bm.width / 2]
    x, y = bm._to_xy(uvc[:, 0], uvc[:, 1])
    px, py = project(np.c_[x, y, np.full(3, bm.floor)], intr, posx)
    corners(img, list(zip(px, py)))
    return img, (px, py)


def orientation(pxy):
    """지도(A→B 오른쪽, A→C 아래)와 사진의 A→B, A→C 방향 비교 → 설명 문자열"""
    px, py = pxy
    ab = np.array([px[1] - px[0], py[1] - py[0]])
    ac = np.array([px[2] - px[0], py[2] - py[0]])
    rot = math.degrees(math.atan2(ab[1], ab[0]))
    det = ab[0] * ac[1] - ab[1] * ac[0]
    mirrored = det < 0
    def dirname(v):
        ang = math.degrees(math.atan2(v[1], v[0])) % 360
        return ["오른쪽", "아래", "왼쪽", "위"][int(((ang + 45) % 360) // 90)]
    return (f"사진에서 A→B(+u) 는 {dirname(ab)}, A→C(+v) 는 {dirname(ac)} — 지도는 A→B 오른쪽 · A→C 아래로 그림 "
            f"→ 지도 = 사진을 {(-rot) % 360:.0f}° 돌린 것" + (" + 좌우 뒤집힘 (거울상)" if mirrored else " (뒤집힘 없음)"),
            {"rotate_deg": round((-rot) % 360, 1), "mirrored": bool(mirrored)})


def main(argv=None):
    import cv2
    ap = argparse.ArgumentParser(description="막힌 칸 원인 (구멍 vs 높이) + 구멍 줄이기 시험")
    ap.add_argument("--from", dest="src", required=True, help="camera_only 결과 폴더 (capture.npz · summary.json)")
    ap.add_argument("--joints", type=float, nargs=6, required=True, metavar="J")
    ap.add_argument("--floor-z", type=float, default=None)
    ap.add_argument("--tcp-length", type=float, default=None)
    ap.add_argument("--max-hole-px", type=int, default=1500, help="(b) 채울 구멍 최대 넓이(픽셀)")
    ap.add_argument("--out", help="결과 폴더 (기본: --from 폴더 안 hole_check/)")
    args = ap.parse_args(argv)
    common.set_tcp_length(args.tcp_length)
    common.set_floor_z(args.floor_z)
    config = common.sejin_config()
    from vision import bag
    src = Path(args.src)
    out = Path(args.out) if args.out else src / "hole_check"
    out.mkdir(parents=True, exist_ok=True)
    cap = common.load_capture(str(src / "capture.npz"))
    rect = json.loads((src / "summary.json").read_text(encoding="utf-8"))["shots"][0]["rect"]
    r = bag.BagRect(**{k: 0.0 for k in bag.BagRect.__dataclass_fields__})
    r.x, r.y, r.yaw, r.long, r.short = rect["x"], rect["y"], rect["yaw"], rect["long"], rect["short"]
    bag.apply_rect(r)
    posx = common.assumed_posx(list(args.joints))
    color, depth0, intr = cap["shots"][0]
    floor = float(config.BASKET_CENTER[2])

    variants = {"0_original (shot 1)": depth0}
    merged = merge_shots([s[1] for s in cap["shots"]])
    variants["a_merge3 (median of valid)"] = merged
    filled_b, info_b = fill_small_holes(depth0, intr, posx, floor, args.max_hole_px)
    variants["b_fill_small_floor_holes"] = filled_b
    filled_ab, info_ab = fill_small_holes(merged, intr, posx, floor, args.max_hole_px)
    variants["ab_merge3+fill"] = filled_ab

    results, maps = {}, []
    for name, d in variants.items():
        bm, cat, hole = classify(d, intr, posx)
        st = stats(bm, cat)
        st["depth0_pct_image"] = round(100 * float((d == 0).mean()), 2)
        results[name] = st
        maps.append(draw_map(bm, cat, f"{name}: blocked {st['blocked']} (hole {st['blocked_hole_pct']}%)"))
        if name.startswith("0_"):
            photo, pxy = draw_photo(color, bm, cat, intr, posx)
            orient_text, orient = orientation(pxy)
    results["b_fill_info"] = info_b
    results["ab_fill_info"] = info_ab
    results["orientation"] = orient

    # 범례
    leg = np.full((40 * len(COLORS) + 10, 300, 3), 255, np.uint8)
    for k, (key, col) in enumerate(COLORS.items()):
        cv2.rectangle(leg, (10, 10 + 40 * k), (40, 40 + 40 * k), col, -1)
        cv2.rectangle(leg, (10, 10 + 40 * k), (40, 40 + 40 * k), (0, 0, 0), 1)
        cv2.putText(leg, NAMES[key], (50, 32 + 40 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    first = common.side_by_side(photo, maps[0], height=photo.shape[0])
    first = np.hstack([first, np.vstack([leg, np.full((first.shape[0] - leg.shape[0], leg.shape[1], 3), 255, np.uint8)])]) \
        if first.shape[0] >= leg.shape[0] else first
    cv2.imwrite(str(out / "cells_photo_vs_map.png"), first)
    row = [cv2.resize(m, (m.shape[1], maps[0].shape[0])) for m in maps]
    gap = np.full((maps[0].shape[0], 12, 3), 255, np.uint8)
    cv2.imwrite(str(out / "compare_holes.png"), np.hstack(sum(([m, gap] for m in row), [])[:-1]))
    (out / "hole_check.json").write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"\n[방향] {orient_text}")
    print(f"{'시험':30s} {'사진 깊이0%':>9s} {'막힘':>5s} {'구멍때문':>8s} {'높이때문':>8s} {'모르는칸':>6s} {'빈칸%':>6s} {'가장 큰 빈 직사각형':>16s}  놓을 자리")
    for name, st in results.items():
        if not isinstance(st, dict) or "blocked" not in st:
            continue
        sp = ", ".join(f"{k}:{'O' if v else 'X'}" for k, v in st["spots"].items())
        print(f"{name:30s} {st['depth0_pct_image']:>9.2f} {st['blocked']:>5d} {st['blocked_hole']:>4d}({st['blocked_hole_pct']:>4.1f}%) "
              f"{st['blocked_height']:>4d}({st['blocked_height_pct']:>4.1f}%) {st['unknown']:>6d} {st['free_pct_inner']:>6.1f} "
              f"{st['largest_free_mm'][0]:>7.0f}x{st['largest_free_mm'][1]:<6.0f}mm  {sp}")
    print(f"(b) 채운 구멍: 원본 {info_b['filled']}/{info_b['holes']}개 ({info_b['filled_px']}px), 합친 뒤 {info_ab['filled']}/{info_ab['holes']}개 ({info_ab['filled_px']}px)")
    print(f"그림: {out / 'cells_photo_vs_map.png'} · {out / 'compare_holes.png'} · 숫자: {out / 'hole_check.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
