"""합성 봉투 장면 — 카메라가 없을 때 스크립트가 끝까지 도는지 확인용 (실제 인식 성능과는 무관)

  탁자(봉투 바닥 높이) 위에 흰 봉투(얇은 직사각형) + 그 안에 물건 몇 개를 놓고,
  주어진 TCP 자세의 손목 카메라(세진 T_gripper2camera)에서 본 컬러 · 깊이(mm, 컬러에 맞춘 깊이)를 광선 추적으로 만든다.
  비닐에서 깊이가 안 읽히는 것을 흉내 내려고 봉투 위 몇 군데는 깊이 0.

  python3 synth.py --out synth.npz              # BASKET_VIEW_POSE (FK) 에서 본 장면
  python3 synth.py --empty --out empty.npz      # 빈 봉투
"""
import argparse
import math

import numpy as np

import common

W, H = 1280, 720
INTR = {"fx": 910.0, "fy": 910.0, "ppx": 640.0, "ppy": 360.0}      # D435 컬러 1280x720 대략


def default_scene(empty=False, seed=0):
    """base 좌표(mm) 상자 목록 — (이름, 중심 x, y, 바닥 z, 길이, 폭, 높이, yaw deg, BGR)"""
    config = common.sejin_config()
    cx, cy, fz = config.BASKET_CENTER[:3]
    bag = ("bag", cx + 15.0, cy - 10.0, fz, 280.0, 200.0, 3.0, 8.0, (236, 238, 240))   # 예시 자리에서 조금 비켜 · 돌려 놓음
    items = [] if empty else [
        ("cup_ramen", cx - 35.0, cy + 15.0, fz + 3.0, 95.0, 95.0, 105.0, 0.0, (40, 40, 200)),
        ("snack_box", cx + 70.0, cy - 40.0, fz + 3.0, 150.0, 60.0, 35.0, 20.0, (30, 140, 230)),
    ]
    return [bag] + items


def _ray_box(o, d, box):
    """광선(base) 과 yaw 상자의 교차 거리 t (없으면 inf). o: (3,), d: (N, 3)"""
    _, x, y, z0, L, Wd, Hh, yaw, _ = box
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    R = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])                  # base → 상자 좌표
    oo = R @ (o - np.array([x, y, z0 + Hh / 2]))
    dd = d @ R.T
    half = np.array([L / 2, Wd / 2, Hh / 2])
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-half - oo) / dd
        t2 = (half - oo) / dd
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmax > 0)
    return np.where(hit, np.maximum(tmin, 0), np.inf)


def render(posx, scene=None, intr=INTR, size=(W, H), seed=0, holes=True):
    """→ (컬러 BGR uint8, 깊이 mm uint16, 내부값). 깊이 = 카메라 광축 방향 거리 (aligned depth 와 같은 뜻)"""
    config = common.sejin_config()
    from vision import geometry as G
    rng = np.random.default_rng(seed)
    w, h = size
    scene = scene or default_scene()
    T = G.pose_matrix(posx) @ G._GRIPPER2CAM
    Rc, o = T[:3, :3], T[:3, 3]
    vs, us = np.mgrid[0:h, 0:w]
    rays_cam = np.stack([(us - intr["ppx"]) / intr["fx"], (vs - intr["ppy"]) / intr["fy"], np.ones_like(us, float)], -1).reshape(-1, 3)
    d = rays_cam @ Rc.T                                               # 카메라 z=1 인 광선 → t 가 곧 깊이(mm)
    floor = float(config.BASKET_CENTER[2])
    with np.errstate(divide="ignore"):
        t_floor = np.where(d[:, 2] < 0, (floor - o[2]) / d[:, 2], np.inf)
    best_t, best_k = t_floor.copy(), np.full(len(d), -1)
    for k, box in enumerate(scene):
        t = _ray_box(o, d, box)
        closer = t < best_t
        best_t[closer], best_k[closer] = t[closer], k
    depth = np.where(np.isfinite(best_t), best_t, 0).reshape(h, w)
    # 컬러: 탁자 나무색 + 무늬, 물건 색 + 잡음
    P = o + d * np.where(np.isfinite(best_t), best_t, 0)[:, None]
    wood = (np.array([70, 105, 150]) + 18 * np.sin(P[:, 0:1] / 9.0) + 10 * np.sin(P[:, 1:2] / 23.0))
    color = np.where(best_k[:, None] < 0, wood, 0.0)
    for k, box in enumerate(scene):
        sel = best_k == k
        base = np.array(box[8], float)
        if box[0] == "bag":                                            # 비닐 주름
            shade = 12 * np.sin(P[sel, 0:1] / 6.0 + P[sel, 1:2] / 11.0)
            color[sel] = base + shade
        else:
            color[sel] = base
    color = np.clip(color + rng.normal(0, 4, color.shape), 0, 255).astype(np.uint8).reshape(h, w, 3)
    depth = depth + rng.normal(0, 1.0, depth.shape) * (depth > 0)
    if holes:                                                          # 비닐 반사로 깊이가 빠진 곳 (봉투 위 몇 군데)
        bag_px = (best_k == 0).reshape(h, w)
        ys, xs = np.nonzero(bag_px)
        for _ in range(12 if len(ys) else 0):
            i = rng.integers(len(ys))
            r = int(rng.integers(6, 18))
            y0, x0 = ys[i], xs[i]
            depth[max(0, y0 - r):y0 + r, max(0, x0 - r):x0 + r] = 0
    return color, np.clip(depth, 0, 65535).astype(np.uint16), dict(intr)


def shots(posx, n=3, scene=None, seed=0):
    """BAG_SHOTS 장 — 잡음만 조금씩 다르게"""
    return [render(posx, scene, seed=seed + i) for i in range(n)]


def main():
    ap = argparse.ArgumentParser(description="합성 봉투 장면 npz (카메라 없이 도구 확인용)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--empty", action="store_true", help="물건 없는 빈 봉투")
    ap.add_argument("--positions", help="positions.json 경로 (세진 폴더에 복사하지 않음)")
    ap.add_argument("--tcp-length", type=float, default=None,
                    help=f"플랜지~TCP 길이 mm (기본 {common.TCP_MM:g} = 실측, 세진 config 는 200)")
    args = ap.parse_args()
    pos = common.apply_positions(args.positions)
    common.set_tcp_length(args.tcp_length)
    config = common.sejin_config()
    posx = common.assumed_posx()
    rep = common.pose_report(posx)
    common.print_pose_report(rep, "합성 장면 카메라 (BASKET_VIEW_POSE 의 FK)")
    out = args.out or str(common.new_out_dir("synth") / ("synth_empty.npz" if args.empty else "synth.npz"))
    s = shots(posx, config.BAG_SHOTS, default_scene(args.empty))
    common.save_capture(out, s, tcp_posx=posx, tcp_posj=config.BASKET_VIEW_POSE, tcp_source="assumed_fk",
                        camera_source="synthetic", meta={"scene": default_scene(args.empty)}, positions=pos)
    print(f"저장: {out} ({len(s)}장, {s[0][0].shape[1]}x{s[0][0].shape[0]}, 깊이 0 비율 {np.mean(s[0][1] == 0) * 100:.1f}%)")


if __name__ == "__main__":
    main()
