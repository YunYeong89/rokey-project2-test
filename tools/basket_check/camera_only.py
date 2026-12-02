#!/usr/bin/env python3
"""카메라만으로 봉투 인식 확인 — 로봇 불필요 (팔을 움직이는 코드 없음)

  # 실제 카메라 (realsense 노드가 /camera/... 를 발행 중일 때)
  python3 camera_only.py
  # 저장된 캡처 · 합성 장면으로
  python3 camera_only.py --npz out/.../capture.npz

봉투 인식은 실제와 같은 조건: 세진 vision/bag.py 의 BagMasker(Grounding DINO + SAM2) 로 BAG_SHOTS 장.
로봇 TCP 가 없으면 로봇 좌표 변환 · BAG_MAX_SHIFT 판정을 할 수 없으므로 결과를 나눠서 표시:
  - 검출 성공/실패 (사진만으로)
  - 봉투 중심에서 거리 — TCP 가 있을 때만 (npz 에 TCP 가 있거나 --assume-view-pose)
판정은 이 도구에서만 (세진 코드는 import 만).
결과: out/<시각>_camera_only/ (overlay PNG · summary.json · 실제 카메라면 capture.npz)
  그림: 깊이 0 = 빨강, 봉투 마스크 = 파랑, 직사각형 = 초록, 중심 = 빨강 점, 찾을 점(hint) = 노랑 +, 오른쪽 = 빈칸 지도
"""
import argparse
import json
import math
import sys
import time

import numpy as np

import common


def capture_live(n):
    """세진 vision.camera.Camera 로 n 장 (부를 때마다 새로 들어온 사진)"""
    import rclpy
    from vision.camera import Camera
    if not rclpy.ok():
        rclpy.init()
    cam = Camera()
    shots = []
    for i in range(n):
        shots.append(cam.capture(rclpy))
        print(f"  사진 {i + 1}/{n}: 컬러 {shots[-1][0].shape[1]}x{shots[-1][0].shape[0]}, 깊이 0 비율 {np.mean(shots[-1][1] == 0) * 100:.1f}%")
        time.sleep(0.2)
    cam.destroy_node()
    return shots


def judge_shot(masker, color, depth, intr, posx):
    """사진 한 장 → 판정 dict (+ 그림용 mask, corners_px, center_px, hint_px, rect)"""
    config = common.sejin_config()
    from vision import bag
    hint = bag.base_to_pixel(config.BASKET_CENTER[:3], intr, posx) if posx else (color.shape[1] / 2, color.shape[0] / 2)
    res = {"detected": False, "score": None, "mask_area_pct": None, "depth_read_pct": None, "depth_ok": None,
           "rect": None, "dist_to_center_mm": None, "shift_ok": None, "cut_mm": None, "problems": []}
    draw = {"mask": None, "corners_px": None, "center_px": None, "hint_px": hint}
    cands = masker.masks(color, hint)
    if not cands:
        res["problems"].append("봉투 마스크 없음 (Grounding DINO · SAM2 점수가 BAG_MIN_SCORE 미만)")
        return res, draw
    res["detected"] = True
    for k, (score, mask) in enumerate(cands):
        m = mask.astype(bool)
        if k == 0:                                                     # 사진만으로 보는 값 (가장 점수 높은 후보)
            res["score"] = round(float(score), 3)
            res["mask_area_pct"] = round(float(m.mean() * 100), 1)
            res["depth_read_pct"] = round(float((depth[m] > 0).mean() * 100), 1)
            res["depth_ok"] = bool((depth[m] > 0).mean() >= config.BAG_MIN_DEPTH)
            draw["mask"] = m
        if not posx:
            break
        # TCP 가 있을 때만: 세진과 같은 계산으로 로봇 좌표 직사각형 · 중심 거리 (판정은 여기서)
        P, ratio = bag.mask_points(m, depth, intr, posx)
        if len(P) == 0:
            res["problems"].append(f"후보 {k + 1}: 깊이 {ratio * 100:.0f}% 만 읽힘 (기준 {config.BAG_MIN_DEPTH * 100:.0f}%)")
            continue
        g, org = bag.top_view(P)
        cut = bag.cut_off(P, m, g, org)
        try:
            r = bag.fit_rect(g, org, default_yaw=float(config.BASKET_YAW))
        except bag.BagError as e:
            res["problems"].append(f"후보 {k + 1}: 직사각형 맞추기 실패 — {e}")
            continue
        dist = math.hypot(r.x - config.BASKET_CENTER[0], r.y - config.BASKET_CENTER[1])
        res.update(score=round(float(score), 3), rect={"x": round(r.x, 1), "y": round(r.y, 1), "yaw": round(r.yaw, 1),
                                                       "long": round(r.long, 1), "short": round(r.short, 1),
                                                       "seen_long": round(r.seen_long, 1), "seen_short": round(r.seen_short, 1)},
                   dist_to_center_mm=round(dist, 1), shift_ok=dist <= config.BAG_MAX_SHIFT, cut_mm=round(float(cut), 1))
        if cut > config.BAG_MAX_CUT:
            res["problems"].append(f"봉투가 사진 밖으로 {cut:.0f}mm 잘림 (기준 {config.BAG_MAX_CUT:.0f}mm)")
        if dist > config.BAG_MAX_SHIFT:
            res["problems"].append(f"봉투 중심이 기준 자리에서 {dist:.0f}mm (기준 BAG_MAX_SHIFT {config.BAG_MAX_SHIFT:.0f}mm)")
        draw.update(mask=m, corners_px=[bag.base_to_pixel([*c, config.BASKET_CENTER[2]], intr, posx) for c in r.corners()],
                    center_px=bag.base_to_pixel([r.x, r.y, config.BASKET_CENTER[2]], intr, posx))
        draw["rect_obj"] = r
        break
    return res, draw


def basket_map(shot, posx, rect, out_dir, white_is_bag=False):
    """인식한 직사각형을 (이 프로세스의 config 에만) 봉투 자리로 → BasketMap 빈칸 지도 그림"""
    config = common.sejin_config()
    from logic import pick_place as PP
    from logic.basket import BasketMap
    from vision import bag, geometry
    if rect is not None:
        bag.apply_rect(rect)
    color, depth, intr = shot
    white_pct = None
    if white_is_bag:                                                    # 흰 비닐은 봉투 바닥으로 (이 도구에서만)
        depth, white = common.white_to_floor(color, depth, intr, posx)
        white_pct = round(float(white.mean() * 100), 1)
        import cv2
        cv2.imwrite(str(out_dir / "white_as_bag.png"), common.overlay(color, depth, white, text=[f"white -> bag floor ({white_pct}% of image)"]))
    bm = BasketMap(geometry.depth_to_base_points(depth, intr, posx), camera=geometry.camera_position(posx))
    # 세진이 실제로 넣는 모양 그대로 (콜라: 세운 채 입구에 못 들어가면 눕혀서 → 122x66mm). 팔 · 카메라 없이 계산만
    item, mode = PP.PickPlace(None, None, None, PP.load_products()).bag_ways("cola")[0]
    plan = bm.plan(item)
    path = str(out_dir / "basket_map.png")
    bm.draw(plan, path=path)
    spot = plan.spot
    return path, {"white_is_bag": white_is_bag, "white_pct_image": white_pct,
                  "objects_detail": [{"top": round(o.top), "size": [round(o.length), round(o.width)], "xy": [round(o.x), round(o.y)]} for o in bm.objects],
                  "objects": len(bm.objects), "points_inside": int(bm.points_inside),
                  "cola_mode": mode, "cola_footprint_mm": [round(item.length), round(item.width)],
                  "cola_spot": None if spot is None else {"x": round(spot.x, 1), "y": round(spot.y, 1), "base": round(spot.base, 1)},
                  "moves": len(plan.moves), "basket_center": [round(v, 1) for v in config.BASKET_CENTER[:3]],
                  "basket_size": list(config.BASKET_SIZE), "basket_yaw": round(float(config.BASKET_YAW), 1)}


def main(argv=None):
    ap = argparse.ArgumentParser(description="카메라만으로 봉투 인식 확인 (로봇 불필요)")
    ap.add_argument("--npz", help="저장된 캡처(capture_basket.py · synth.py · 이 도구) — 없으면 실제 카메라 토픽")
    ap.add_argument("--shots", type=int, default=None, help="찍을 장수 (기본 세진 BAG_SHOTS)")
    ap.add_argument("--positions", help="positions.json 경로 (세진 폴더에 복사하지 않음)")
    ap.add_argument("--assume-view-pose", action="store_true",
                    help="TCP 가 없을 때 BASKET_VIEW_POSE 자세로 찍었다고 보고 계산 (대략 — 좌표 · 거리는 참고만)")
    ap.add_argument("--bag-prompt", action="append", default=None,
                    help="봉투를 찾을 말 (Grounding DINO, 여러 번 가능). 기본 세진 BAG_PROMPTS ['white plastic bag']. "
                         "장바구니면 예: --bag-prompt 'plastic shopping basket' (이 실행에만 적용)")
    ap.add_argument("--tcp-length", type=float, default=None,
                    help=f"플랜지~TCP 길이 mm (기본 {common.TCP_MM:g} = 실측, 세진 config 는 200)")
    ap.add_argument("--joints", type=float, nargs=6, metavar="J", default=None,
                    help="찍을 때 관절 각도 6개 (deg, 펜던트 화면) — 로봇 연결 없이 카메라 자세를 계산 (TCP 대신)")
    ap.add_argument("--floor-z", type=float, default=None,
                    help="봉투 바닥 높이 mm (로봇 base 기준, 이 실행만). positions.json 에 봉투 바닥 중심이 없을 때")
    ap.add_argument("--white-is-bag", action="store_true",
                    help="봉투 직사각형 안의 흰 픽셀은 봉투(빈 바닥)로 봄 — 우리 상품에는 흰색이 없음 (빈칸 지도에만, 봉투 인식은 그대로)")
    ap.add_argument("--white-sat", type=int, default=None, help="흰색으로 볼 최대 채도 (HSV 0~255, 기본 70)")
    ap.add_argument("--white-val", type=int, default=None, help="흰색으로 볼 최소 밝기 (HSV 0~255, 기본 85 — 그늘진 비닐까지면 낮추기)")
    ap.add_argument("--bag-size", type=float, nargs=2, metavar=("L", "S"), default=None,
                    help="봉투 직사각형 크기 mm (긴 쪽 짧은 쪽, 이 실행만). 세진 기본 200 150")
    ap.add_argument("--center", type=float, nargs=2, metavar=("X", "Y"), default=None,
                    help="봉투 기준 자리 mm (positions.json 의 봉투 바닥 중심 대신, 이 실행만)")
    ap.add_argument("--out", help="결과 폴더 (기본 out/<시각>_camera_only)")
    args = ap.parse_args(argv)

    pos = common.apply_positions(args.positions)
    common.set_tcp_length(args.tcp_length)
    if args.white_sat is not None:
        common.WHITE_SAT_MAX = args.white_sat
    if args.white_val is not None:
        common.WHITE_VAL_MIN = args.white_val
    common.set_floor_z(args.floor_z)
    common.set_bag_size(args.bag_size)
    common.set_center(args.center)
    config = common.sejin_config()
    common.set_bag_prompts(args.bag_prompt)
    out_dir = common.new_out_dir("camera_only") if not args.out else common.Path(args.out)
    common.redirect_outputs(out_dir)
    n = args.shots or config.BAG_SHOTS
    print(f"[camera_only] ROS_DOMAIN_ID={common.domain()} · positions: {pos['file'] or '없음 (세진 예시값)'} · 결과: {out_dir}")

    if args.npz:
        cap = common.load_capture(args.npz)
        shots = cap["shots"][:n]
        posx, tcp_src = cap["tcp_posx"], cap["tcp_source"]
        print(f"[camera_only] {args.npz}: {len(shots)}장 ({cap['camera_source']}, TCP: {tcp_src})")
    else:
        print(f"[camera_only] 카메라 토픽에서 {n}장: {config.COLOR_TOPIC}, {config.DEPTH_TOPIC}")
        shots = capture_live(n)
        posx, tcp_src = None, "none"
        common.save_capture(str(out_dir / "capture.npz"), shots, camera_source="ros_camera", positions=pos)
    if args.joints:                                                    # 펜던트 관절값 → FK (실측 TCP 길이)
        posx, tcp_src = common.assumed_posx(list(args.joints)), "pendant_joints"
    elif posx is None and args.assume_view_pose:
        posx, tcp_src = common.assumed_posx(), "assumed_fk"
    if posx is not None:
        common.print_pose_report(common.pose_report(posx), f"TCP ({tcp_src})")

    from vision import bag
    masker = bag.BagMasker()
    masker.new_scene()
    results, draws = [], []
    for i, (color, depth, intr) in enumerate(shots):
        t0 = time.time()
        r, d = judge_shot(masker, color, depth, intr, posx)
        r["seconds"] = round(time.time() - t0, 1)
        results.append(r)
        draws.append(d)

    import cv2
    found = [r for r in results if r["detected"]]
    dists = [r["dist_to_center_mm"] for r in results if r["dist_to_center_mm"] is not None]
    centers = np.array([[r["rect"]["x"], r["rect"]["y"]] for r in results if r["rect"]])
    spread = float(np.linalg.norm(centers - np.median(centers, 0), axis=1).max()) if len(centers) >= 2 else None
    for i, ((color, depth, _), r, d) in enumerate(zip(shots, results, draws)):
        text = [f"shot {i + 1}: " + ("bag FOUND" if r["detected"] else "bag NOT found")
                + (f"  score {r['score']}" if r["score"] is not None else ""),
                f"depth read in mask {r['depth_read_pct']}% (min {config.BAG_MIN_DEPTH * 100:.0f}%)" if r["detected"] else "",
                (f"center dist {r['dist_to_center_mm']}mm (max {config.BAG_MAX_SHIFT:.0f})" if r["dist_to_center_mm"] is not None
                 else "center dist: n/a (no robot TCP)")]
        img = common.overlay(color, depth, d["mask"], d["corners_px"], d["center_px"], d["hint_px"], [t for t in text if t])
        cv2.imwrite(str(out_dir / f"shot{i + 1}_overlay.png"), img)

    map_info, map_path = None, None
    if posx is not None:
        best = next((d.get("rect_obj") for d in draws if d.get("rect_obj") is not None), None)
        try:
            map_path, map_info = basket_map(shots[0], posx, best, out_dir, args.white_is_bag)
        except Exception as e:                                        # noqa: BLE001 — 지도 실패는 결과에 남김
            map_info = {"error": f"{type(e).__name__}: {e}"}
    first = cv2.imread(str(out_dir / "shot1_overlay.png"))
    cv2.imwrite(str(out_dir / "result.png"), common.side_by_side(first, map_path) if map_path else first)

    summary = {
        "detection": {"found": len(found), "shots": len(results), "ok": len(found) == len(results)},
        "center_distance": ({"available": True, "tcp_source": tcp_src, "mm": dists, "max_shift": config.BAG_MAX_SHIFT,
                             "ok": bool(dists) and all(v <= config.BAG_MAX_SHIFT for v in dists),
                             "spread_mm": None if spread is None else round(spread, 1), "max_spread": config.BAG_MAX_SPREAD}
                            if posx is not None else {"available": False, "why": "로봇 TCP 없음 (--assume-view-pose 로 대략 계산 가능)"}),
        "positions": pos, "shots": results, "basket_map": map_info, "out": str(out_dir),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding="utf-8")

    print("\n===== 결과 =====")
    print(f"검출: {'✅ 성공' if summary['detection']['ok'] else '⚠️ 일부/전부 실패'} ({len(found)}/{len(results)}장)"
          + (f", 점수 {[r['score'] for r in results]}, 마스크 안 깊이 읽힘 {[r['depth_read_pct'] for r in results]}% "
             f"(기준 {config.BAG_MIN_DEPTH * 100:.0f}%)" if found else ""))
    cd = summary["center_distance"]
    if cd["available"]:
        print(f"중심에서 거리 [TCP: {tcp_src}{' — 대략' if tcp_src == 'assumed_fk' else ''}]: {cd['mm']}mm "
              f"(기준 {config.BAG_MAX_SHIFT:.0f}mm 이내 {'✅' if cd['ok'] else '⚠️'})"
              + (f", 장마다 차이 {cd['spread_mm']}mm (기준 {config.BAG_MAX_SPREAD:.0f})" if cd["spread_mm"] is not None else ""))
    else:
        print(f"중심에서 거리: 계산 불가 — {cd['why']}")
    for i, r in enumerate(results):
        for p in r["problems"]:
            print(f"  shot {i + 1}: {p}")
    if map_info:
        print(f"빈칸 지도: {map_info}")
    print(f"그림: {out_dir / 'result.png'} · 장별 {out_dir}/shot*_overlay.png · {out_dir / 'summary.json'}")
    return 0 if summary["detection"]["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
