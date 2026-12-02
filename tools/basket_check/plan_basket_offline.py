#!/usr/bin/env python3
"""저장된 캡처(npz)로 세진 봉투 계획을 그대로 재생 — 실제 로봇 · ROS · OpenAI 없음

세진 PickPlace 의 진짜 함수(ensure_bag → prepare_basket → scan_basket → place_in_basket)를 돌리되
  팔   = 세진 SimArm (가상 팔, 계산만 · 기다리지 않음) — 캡처한 관절에서 시작, 캡처 자세에서는 캡처한 TCP 를 그대로
  카메라 = npz 의 사진을 돌려 가며 줌
물건마다 놓을 자리를 찾고, 놓았다고 기록(placed)해 다음 물건 계획에 반영한다 (사진은 그대로 — 실제로 넣은 물건은 안 보임).

  python3 plan_basket_offline.py out/.../capture.npz
  python3 plan_basket_offline.py capture.npz --items cola,cola,cup_ramen,snack_bag --box-wall 0     # 비닐봉투 (벽 없음)
결과: out/<시각>_plan/ — bag.png(봉투 인식) · step<k>_<상품>.png(빈칸 지도) · plan.log · plan.json
"""
import argparse
import contextlib
import io
import json
import math
import shutil
import sys
import time

import numpy as np

import common

DEFAULT_ITEMS = "cola,cup_ramen,snack_bag,pepero"


class Tee(io.TextIOBase):
    def __init__(self, *streams):
        self.streams = streams

    def write(self, s):
        for st in self.streams:
            st.write(s)
        return len(s)

    def flush(self):
        for st in self.streams:
            st.flush()


def make_arm(capture):
    """세진 SimArm (가상 팔) — 기다리지 않고, 캡처 자세에서는 캡처한 TCP 를 돌려줌 (카메라 좌표가 실제와 같게)"""
    from robot.sim_arm import SimArm

    class OfflineArm(SimArm):
        calls = []

        def _sleep(self, dt):
            pass

        def current_posx(self):
            if capture["tcp_posx"] and max(abs(a - b) for a, b in zip(self.q, capture["tcp_posj"])) < 0.5:
                return list(capture["tcp_posx"])
            return super().current_posx()

        def movej(self, joints, slow=False):
            self.calls.append(("movej", [round(float(v), 1) for v in joints]))
            return super().movej(joints, slow)

        def pick(self, *a, **kw):
            self.calls.append(("pick",))
            return super().pick(*a, **kw)

        def place(self, pose, *a, **kw):
            self.calls.append(("place", [round(float(v), 1) for v in pose]))
            return super().place(pose, *a, **kw)

        def home(self):
            self.calls.append(("home",))
            return super().home()

    return OfflineArm(speed=1000.0, start=list(capture["tcp_posj"]))


class NpzCamera:
    """세진 Camera 대신 — capture(rclpy) 마다 npz 사진을 차례로.
    paint=True 면 이미 놓았다고 기록한 물건(pp.placed)의 윗면을 사진에 그려 넣음 — 세진 BasketMap 은 빈자리를 깊이로만 보므로,
    안 그리면 같은 자리를 또 고름 (사진은 캡처한 그대로라 실제로 넣은 물건이 안 보이기 때문). 그려 넣는 것은 윗면 직사각형만 (가상)"""

    def __init__(self, shots, posx, placed=None, paint=True, white=None):
        self.shots, self.k, self.posx, self.placed, self.paint = shots, 0, posx, placed, paint
        self.white = white                     # white() 가 True 면 흰 비닐 → 봉투 바닥 (봉투 자리를 안 뒤, 봉투 인식 사진에는 안 씀)
        self._rays = None

    def _ray_dirs(self, h, w, intr):
        from vision import geometry as G
        if self._rays is None:
            T = G.pose_matrix(self.posx) @ G._GRIPPER2CAM
            vs, us = np.mgrid[0:h, 0:w]
            cam = np.stack([(us - intr["ppx"]) / intr["fx"], (vs - intr["ppy"]) / intr["fy"], np.ones((h, w))], -1).reshape(-1, 3)
            self._rays = (T[:3, 3], cam @ T[:3, :3].T)           # 카메라 z=1 광선 → 교차 t 가 곧 깊이(mm)
        return self._rays

    def capture(self, rclpy=None):
        s = self.shots[self.k % len(self.shots)]
        self.k += 1
        color, depth, intr = s[0].copy(), s[1].copy(), dict(s[2])
        if self.white is not None and self.white():
            depth, _ = common.white_to_floor(color, depth, intr, self.posx)
        placed = self.placed() if callable(self.placed) else (self.placed or [])
        if self.paint and placed:
            config = common.sejin_config()
            h, w = depth.shape
            o, d = self._ray_dirs(h, w, intr)
            dflat, cflat = depth.reshape(-1).astype(float), color.reshape(-1, 3)
            yaw = math.radians(config.BASKET_YAW)
            c, sn = math.cos(yaw), math.sin(yaw)
            for p in placed:
                ztop = config.BASKET_CENTER[2] + p.top
                with np.errstate(divide="ignore", invalid="ignore"):
                    t = (ztop - o[2]) / d[:, 2]
                hx, hy = o[0] + t * d[:, 0] - p.x, o[1] + t * d[:, 1] - p.y
                u, v = hx * c + hy * sn, -hx * sn + hy * c
                inside = (t > 0) & (np.abs(u) <= p.du / 2) & (np.abs(v) <= p.dv / 2) & ((dflat == 0) | (t < dflat))
                dflat[inside] = t[inside]
                cflat[inside] = (90, 90, 90)
            depth = np.clip(dflat, 0, 65535).astype(np.uint16).reshape(h, w)
            color = cflat.reshape(color.shape)
        return color, depth, intr


def run(npz, items, out_dir, box_wall=None, bag_detect=True, positions=None, paint=True, white_is_bag=False, joints=None):
    pos = common.apply_positions(positions)
    config = common.sejin_config()
    common.redirect_outputs(out_dir)
    if box_wall is not None:
        config.BOX_WALL_HEIGHT = float(box_wall)
    config.BAG_DETECT = bool(bag_detect)
    cap = common.load_capture(npz)
    if joints:                                                          # 펜던트 관절값 → TCP (로봇 연결 없이)
        cap["tcp_posj"], cap["tcp_posx"], cap["tcp_source"] = list(joints), common.assumed_posx(list(joints)), "pendant_joints"
    if cap["tcp_posx"] is None or cap["tcp_posj"] is None:
        sys.exit("❌ 이 npz 에는 로봇 TCP 가 없습니다 — capture_basket.py 로 찍은 것(또는 synth.py)을 쓰세요 "
                 "(TCP 없는 사진은 camera_only.py 로 인식만 확인)")
    from logic import pick_place as PP

    def no_llm(*a, **kw):                                              # 이 도구는 OpenAI 를 절대 부르지 않음
        raise RuntimeError("plan_basket_offline: LLM 호출 금지")
    PP.llm_order = no_llm

    arm = make_arm(cap)
    view_diff = max(abs(a - b) for a, b in zip(cap["tcp_posj"], config.BASKET_VIEW_POSE))
    print(f"[offline] {npz}: {len(cap['shots'])}장 ({cap['camera_source']}, TCP {cap['tcp_source']}, 찍은 날 {cap['created']})")
    print(f"[offline] positions: {pos['file'] or '없음 (세진 예시값)'} · 상자 벽 {config.BOX_WALL_HEIGHT:g}mm "
          f"({'단단한 상자' if config.BOX_WALL_HEIGHT > 0 else '비닐봉투 — 벽 없음'}) · 봉투 인식 {'켬' if config.BAG_DETECT else '끔'}")
    if view_diff > 0.5:
        print(f"⚠️ 캡처 관절이 BASKET_VIEW_POSE 와 {view_diff:.1f}° 다릅니다 — 계획은 BASKET_VIEW_POSE 로 '움직인 뒤' 찍은 것으로 보지만 "
              "사진은 캡처 자세의 것이라, 이 실행에서는 BASKET_VIEW_POSE 를 캡처 관절로 바꿔서 씁니다")
        config.BASKET_VIEW_POSE = list(cap["tcp_posj"])
    common.print_pose_report(common.pose_report(cap["tcp_posx"]), "캡처 TCP")
    print(f"[TCP 설정] {common.tcp_check(cap['tcp_posx'], cap['tcp_posj'])['note']}")

    holder = {}
    cam = NpzCamera(cap["shots"], cap["tcp_posx"], placed=lambda: holder["pp"].placed, paint=paint,
                    white=(lambda: holder["pp"].bag_rect is not None or not config.BAG_DETECT) if white_is_bag else None)
    if white_is_bag:
        print("[offline] 흰 비닐 = 봉투 바닥: 켬 (봉투 인식 뒤 빈칸 지도에만)")
    pp = holder["pp"] = PP.PickPlace(arm, cam, None, PP.load_products())
    print(f"[offline] 놓은 물건을 사진에 그려 넣기: {'켬 (윗면 직사각형, 가상)' if paint else '끔 — 같은 자리를 또 고를 수 있음'}")
    result = {"npz": str(npz), "positions": pos, "box_wall": config.BOX_WALL_HEIGHT, "bag": None, "steps": [], "arm_calls": None}
    t0 = time.time()
    try:
        pp.use_box_guard()
    except Exception as e:                                              # noqa: BLE001 — 세진 상자 벽 검사가 시작을 거부 (실제와 같음)
        result["bag"] = {"error": f"시작 점검(use_box_guard) 실패 — {type(e).__name__}: {e}"}
        print(f"🛑 상자 벽 검사 시작 실패 — {e}")
        return result
    try:
        r = pp.ensure_bag()
        if r is not None:
            result["bag"] = {"x": round(r.x, 1), "y": round(r.y, 1), "yaw": round(r.yaw, 1), "long": round(r.long, 1),
                             "short": round(r.short, 1), "score": round(float(r.score or 0), 3)}
            dist = ((r.x - pos_center(pos, cap)[0]) ** 2 + (r.y - pos_center(pos, cap)[1]) ** 2) ** 0.5
            result["bag"]["dist_to_center_mm"] = round(dist, 1)
        else:
            result["bag"] = {"detect": "off", "center": config.BASKET_CENTER[:2], "yaw": config.BASKET_YAW}
    except Exception as e:                                              # noqa: BLE001 — 봉투를 못 찾으면 여기서 끝 (실제와 같음)
        result["bag"] = {"error": f"{type(e).__name__}: {e}"}
        print(f"🛑 봉투 인식 실패 — {e}")
        return result
    for k, pid in enumerate(items, 1):
        step = {"k": k, "pid": pid}
        try:
            spot = pp.prepare_basket(pid)
        except Exception as e:                                          # noqa: BLE001
            step["error"] = f"prepare_basket: {type(e).__name__}: {e}"
            spot = None
        img = out_dir / f"step{k}_{pid}.png"
        if (out_dir / "last_basket.png").exists():
            shutil.copy(out_dir / "last_basket.png", img)
            step["image"] = img.name
        if spot is None:
            step.setdefault("result", "자리 없음")
            print(f"  ({k}) {pid}: 놓을 자리 없음" + (f" — {step['error']}" if "error" in step else ""))
            result["steps"].append(step)
            continue
        step.update(result="자리 찾음", spot={"x": round(spot.x, 1), "y": round(spot.y, 1), "base": round(spot.base, 1),
                                           "stacked": bool(spot.stacked), "rotated": bool(spot.rotated)}, mode=pp.reserved_mode)
        if pid in config.FRONT_GRASP:                                   # 세진은 이 상품들을 정면(수평)으로 잡음
            pp.held_front = True
        try:
            pp.place_in_basket(pid)                                     # 가상 팔로 놓는 동작까지 → placed 기록
            step["placed"] = True
        except Exception as e:                                          # noqa: BLE001
            step["placed"] = False
            step["error"] = f"place_in_basket: {type(e).__name__}: {e}"
        print(f"  ({k}) {pid}: ({step['spot']['x']}, {step['spot']['y']}) 높이 {step['spot']['base']}mm "
              f"{'쌓기' if step['spot']['stacked'] else '바닥'} · {step['mode']}" + ("" if step["placed"] else f" — {step['error']}"))
        result["steps"].append(step)
    result["arm_calls"] = arm.calls
    result["home_called"] = any(c[0] == "home" for c in arm.calls)
    result["seconds"] = round(time.time() - t0, 1)
    return result


def pos_center(pos, cap):
    """봉투 중심 기준점 — 티칭값(positions) 또는 캡처 당시 config 의 예시값"""
    return cap["basket_center"][:2]


def main(argv=None):
    ap = argparse.ArgumentParser(description="캡처 npz 로 봉투 인식 + 배치 계획 재생 (로봇 · OpenAI 없음)")
    ap.add_argument("npz")
    ap.add_argument("--items", default=DEFAULT_ITEMS, help=f"넣을 상품 id 순서 (기본 {DEFAULT_ITEMS})")
    ap.add_argument("--box-wall", type=float, default=None, help="상자 벽 높이 mm (0 = 비닐봉투, 기본 세진 config)")
    ap.add_argument("--no-bag-detect", action="store_true", help="봉투 인식 끄고 티칭(예시) 자리 그대로")
    ap.add_argument("--positions", help="positions.json 경로 (세진 폴더에 복사하지 않음)")
    ap.add_argument("--no-paint", action="store_true", help="놓은 물건을 사진에 그려 넣지 않음 (사진 그대로)")
    ap.add_argument("--bag-prompt", action="append", default=None,
                    help="봉투를 찾을 말 (Grounding DINO, 여러 번 가능). 기본 세진 BAG_PROMPTS ['white plastic bag']. "
                         "장바구니면 예: --bag-prompt 'plastic shopping basket' (이 실행에만 적용)")
    ap.add_argument("--tcp-length", type=float, default=None,
                    help=f"플랜지~TCP 길이 mm (기본 {common.TCP_MM:g} = 실측, 세진 config 는 200)")
    ap.add_argument("--floor-z", type=float, default=None,
                    help="봉투 바닥 높이 mm (로봇 base 기준, 이 실행만). positions.json 에 봉투 바닥 중심이 없을 때")
    ap.add_argument("--white-is-bag", action="store_true", help="봉투 안 흰 픽셀은 봉투(빈 바닥)로 봄 (우리 상품에는 흰색 없음)")
    ap.add_argument("--joints", type=float, nargs=6, metavar="J", default=None, help="TCP 없는 npz 에 펜던트 관절값으로 자세를 줌")
    ap.add_argument("--white-sat", type=int, default=None, help="흰색 최대 채도 (기본 70)")
    ap.add_argument("--white-val", type=int, default=None, help="흰색 최소 밝기 (기본 85)")
    ap.add_argument("--bag-size", type=float, nargs=2, metavar=("L", "S"), default=None,
                    help="봉투 직사각형 크기 mm (긴 쪽 짧은 쪽, 이 실행만). 세진 기본 200 150")
    ap.add_argument("--center", type=float, nargs=2, metavar=("X", "Y"), default=None,
                    help="봉투 기준 자리 mm (positions.json 의 봉투 바닥 중심 대신, 이 실행만)")
    ap.add_argument("--out", help="결과 폴더 (기본 out/<시각>_plan)")
    args = ap.parse_args(argv)
    out_dir = common.Path(args.out) if args.out else common.new_out_dir("plan")
    common.set_tcp_length(args.tcp_length)
    if args.white_sat is not None:
        common.WHITE_SAT_MAX = args.white_sat
    if args.white_val is not None:
        common.WHITE_VAL_MIN = args.white_val
    common.set_floor_z(args.floor_z)
    common.set_bag_size(args.bag_size)
    common.set_center(args.center)
    common.set_bag_prompts(args.bag_prompt)
    out_dir.mkdir(parents=True, exist_ok=True)
    items = [s.strip() for s in args.items.split(",") if s.strip()]
    with open(out_dir / "plan.log", "w", encoding="utf-8") as f, contextlib.redirect_stdout(Tee(sys.stdout, f)):
        result = run(args.npz, items, out_dir, args.box_wall, not args.no_bag_detect, args.positions, not args.no_paint,
                     args.white_is_bag, args.joints)
        if (out_dir / "last_bag.jpg").exists():
            shutil.copy(out_dir / "last_bag.jpg", out_dir / "bag.png")
        print("\n===== 결과 =====")
        b = result["bag"] or {}
        if "error" in b:
            print(f"봉투 인식 전에 멈춤: 🛑 {b['error']}" if b["error"].startswith("시작 점검") else f"봉투 인식: 🛑 실패 — {b['error']}")
        elif "x" in b:
            print(f"봉투 인식: ✅ 중심 ({b['x']}, {b['y']}) 방향 {b['yaw']}° {b['long']}x{b['short']}mm, "
                  f"기준 자리에서 {b['dist_to_center_mm']}mm")
        else:
            print(f"봉투 인식: 끔 — 자리 {b.get('center')}")
        ok = [s for s in result["steps"] if s.get("placed")]
        print(f"배치: {len(ok)}/{len(result['steps'])} 개 자리 찾음 · home() 호출 {'⚠️ 있음' if result.get('home_called') else '없음'}"
              f" · {result.get('seconds')}초")
        print(f"그림: {out_dir}/bag.png · {out_dir}/step*.png · 기록: {out_dir}/plan.log · {out_dir}/plan.json")
    (out_dir / "plan.json").write_text(json.dumps(result, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
    return 0 if result["bag"] and "error" not in result["bag"] else 1


if __name__ == "__main__":
    sys.exit(main())
