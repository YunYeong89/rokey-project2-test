"""단단한 상자에 더 담기 — sim/motion_plan.py 의 '캔 한 줄 · 캔 밀기 · 탁자에 놓고 다시 잡기' 를 실제 팔 코드로
(실제 팔과 같은 movej · movel · place · pick 만 쓰고, 상자 벽은 box_walls 의 손 모양 표 · BoxGuard 로 검사)

  캔 한 줄 (config.BOX_CAN_ROW, ROW_CANS) — 캔 축을 상자 짧은 변(v)과 나란히 눕혀 긴 변(u) 방향으로 3개
    첫째: 가운데에서 -ROW_OFFSETS 에 눕혀 놓고 → 닫은 손가락을 캔 안쪽에 내려 벽까지 밂 (상자 끝까지 손이 못 들어가므로)
    둘째: 반대쪽 +ROW_OFFSETS 에 눕혀 놓음
    셋째: 두 캔에 얹히는 높이 + ROW_SETTLE_UP 에서 놓음 → 내려앉으며 둘째를 벽 쪽으로 밀어 셋이 한 층
          (sim/motion_plan.settle 과 같은 '사람이 해 보고 확인한 배치' — 물리 계산 아님)
  탁자에서 다시 잡기 (config.REGRASP) — 정면으로 쥔 상품을 상자에 넣을 방법이 없을 때
    다시 잡는 곳에 쥔 방향 그대로 세워 놓고 → 손을 수평으로 빼고 → 위에서 다시 쥐어 → 상자에 수직으로 (위에서 쥔 상품과 같은 놓기)
"""
import math

import numpy as np

import config
from logic import box_walls, front_grasp
from logic.basket import Item, Placed, Spot


# ------------------------------------------------------------------ 상자 좌표 (u = 긴 쪽, v = 짧은 쪽, 가운데 원점)
def _axes():
    a = math.radians(config.BASKET_YAW)
    return np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])


def to_xy(u, v):
    eu, ev = _axes()
    p = np.array(config.BASKET_CENTER[:2], float) + u * eu + v * ev
    return float(p[0]), float(p[1])


def to_u(x, y):
    eu, _ = _axes()
    return float(np.dot(np.array([x, y], float) - np.array(config.BASKET_CENTER[:2], float), eu))


def _tip_below(width):
    """손가락 끝이 TCP 아래로 내려온 길이 (닫을수록 길어짐) — box_walls 손 모양 표"""
    return float(box_walls.hand_points(round(float(width)))[:, 2].max())


def _finger_half():
    """닫은 손가락 끝 부분이 '손가락이 닫히는 방향' 으로 차지하는 반 폭 — 이 면으로 캔을 밂"""
    P = box_walls.hand_points(0)
    tip = P[P[:, 2] > P[:, 2].max() - 40.0]
    return float(np.abs(tip[:, 0]).max())


def _tilted(pose, deg, axis):
    """놓는 자세를 캔 축(axis, 수평) 둘레로 deg 기울임 — 둥근 캔은 축 둘레 어느 각도로 쥐어도 같음"""
    from scipy.spatial.transform import Rotation
    if not deg:
        return list(pose)
    R = Rotation.from_rotvec(np.asarray(axis, float) * math.radians(deg)).as_matrix() @ box_walls.pose_T(pose)[:3, :3]
    return list(pose[:3]) + front_grasp._zyz(R)


def _hand_box(pose, width):
    """손 모양 점 (상자 좌표 u, v, 바닥 위 높이)"""
    T = box_walls.pose_T(pose)
    P = box_walls.hand_points(round(float(width))) @ T[:3, :3].T + T[:3, 3]
    eu, ev = _axes()
    d = P[:, :2] - np.array(config.BASKET_CENTER[:2], float)
    return np.c_[d @ eu, d @ ev, P[:, 2] - config.BASKET_CENTER[2]]


def _can_gap(Q, cans, length):
    """상자 좌표 점들 Q 와 눕힌 캔들(축 = v, 바닥에 누움) 사이 최소 거리 (음수 = 파고듦)"""
    best = np.inf
    for c in cans:
        rad = np.hypot(Q[:, 0] - c["u"], Q[:, 2] - c["r"]) - c["r"]
        ax = np.abs(Q[:, 1] - c["v"]) - length / 2
        d = np.c_[rad, ax]
        g = np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)
        best = min(best, float(g.min()))
    return best


def _clear_of(pose, width, cans, length, need):
    return not cans or _can_gap(_hand_box(pose, width), cans, length) >= need


def _reach(arm, pose, above):
    if not hasattr(arm, "ik_nearest"):
        return True
    up = list(pose)
    up[2] = above
    return arm.ik_nearest(up) is not None and arm.ik_nearest(pose) is not None


# ------------------------------------------------------------------ 캔 한 줄
def row_cans(pp):
    """상자 안이 모두 '한 줄' 캔이면 그 목록 (u 순서), 아니면 None (다른 상품이 있거나 기록과 안 맞음)"""
    row = getattr(pp, "row", [])
    if len(row) != len(pp.placed) or any(r["placed"] is not p for r, p in zip(row, pp.placed)):
        return None
    return sorted(row, key=lambda r: r["u"])


def _settle_center(a, b, r):
    """두 캔(u, 반지름)에 얹힌 반지름 r 캔의 중심 (u, 바닥 위 높이) — sim/motion_plan._row_candidates 와 같은 식"""
    ra, rb = a["r"], b["r"]
    p, q = np.array([a["u"], ra]), np.array([b["u"], rb])
    R1, R2 = ra + r, rb + r
    D = float(np.linalg.norm(q - p))
    if D >= R1 + R2:
        return (a["u"] + ra + b["u"] - rb) / 2, r
    k = (R1 ** 2 - R2 ** 2 + D ** 2) / (2 * D)
    h = math.sqrt(max(R1 ** 2 - k ** 2, 0.0))
    n = np.array([-(q - p)[1], (q - p)[0]]) / D
    m = p + (q - p) / D * k + n * h
    return float(m[0]), max(float(m[1]), r)


def _push_plan(arm, u0, u1, v, r, length, others):
    """닫은 손가락을 캔(u0) 안쪽에 내려 벽 쪽(u1)으로 밀기 — {위 · 시작 · 끝 · 위} 또는 None
    손 방향 2가지(손가락이 긴 변 / 짧은 변 방향으로 닫힘 — 짧은 변 쪽이 얇아 캔 사이 좁은 틈에 들어감) × 손 높이 여러 개.
    캔 중심보다 높은 곳을 밀면 캔 어깨에 닿아 굴러감. 밀기 경로 전체에서 손이 벽 · 이미 놓은 캔(others)과 떨어져야 함"""
    sg = 1.0 if u1 > u0 else -1.0
    eu, ev = _axes()
    fz = config.BASKET_CENTER[2]
    tip0 = _tip_below(0)
    above = box_walls.above_z(tip0)
    me = [{"u": 0.0, "v": v, "r": r}]
    for h_tip in config.ROW_PUSH_TIP:                                     # 손가락 끝 높이 (바닥 위)
        z = fz + h_tip + tip0
        for along_u in (False, True):
            for flip in (1.0, -1.0):
                ax = (eu if along_u else ev) if config.GRIPPER_CLOSE_AXIS == "x" else (ev if along_u else eu)
                x = np.array([ax[0], ax[1], 0.0]) * flip
                zt = np.array([0.0, 0.0, -1.0])
                ang = front_grasp._zyz(np.column_stack([x, np.cross(zt, x), zt]))
                P = lambda u, zz: list(to_xy(u, v)) + [zz] + ang
                Q0 = _hand_box(P(0.0, z), 0.0)                             # 손 (u=0) 과 캔 사이 거리 → 닿는 거리 찾기
                gap_at = lambda off: _can_gap(Q0, [{"u": sg * off, "v": v, "r": r}], length)
                lo, hi = 0.0, 150.0
                if gap_at(hi) <= 0:
                    continue
                for _ in range(30):                                       # 손 중심 → 캔 중심 거리 중 막 닿는 거리
                    mid = (lo + hi) / 2
                    lo, hi = (mid, hi) if gap_at(mid) <= 0 else (lo, mid)
                touch = hi
                us, ue = u0 - sg * (touch + config.ROW_PUSH_GAP), u1 - sg * touch
                S, E, As, Ae = P(us, z), P(ue, z), P(us, above), P(ue, above)
                path = [P(us + (ue - us) * k / 8.0, z) for k in range(9)] + [P(us, z - (z - above) * k / 4.0) for k in range(4)]
                if not all(box_walls.hand_fits(p, 0.0, config.ROW_HAND_MARGIN) for p in path):
                    continue
                if not all(_clear_of(p, 0.0, others, length, config.ROW_CAN_CLEAR) for p in path):
                    continue
                if hasattr(arm, "ik_nearest") and any(arm.ik_nearest(p) is None for p in (S, E, As, Ae)):
                    continue
                return {"above_start": As, "start": S, "end": E, "above_end": Ae, "u_end": u1,
                        "how": f"손가락 {'긴' if along_u else '짧은'} 변 방향, 끝 높이 {h_tip:.0f}mm"}
    return None


def row_plan(pp, pid, item):
    """한 줄로 놓을 다음 캔 → box_spot dict (mode lying, row 정보) 또는 None (한 줄이 안 됨 → 보통 방법)"""
    if not (config.BOX_CAN_ROW and box_walls.active() and pid in config.ROW_CANS and item.side_grasp):
        return None
    cans = row_cans(pp)
    L, W = config.BASKET_SIZE
    r = item.width / 2
    if cans is None or len(cans) >= 3 or item.height > W - 4.0:
        return None
    if sum(2 * c["r"] for c in cans) + 2 * r > L + 0.5:
        return None
    lying = front_grasp.lying_item(item)
    width = box_walls.release_width(item.width)
    eu, ev = _axes()
    axis = [ev[0], ev[1], 0.0]
    if len(cans) < 2:                                                      # 첫째 · 둘째: 가운데 근처에 놓고 벽까지 밂
        side = -1.0 if not cans else (1.0 if cans[0]["u"] < 0 else -1.0)
        spots = [(side * o, up, tilt, "push", side * (L / 2 - r)) for o in config.ROW_OFFSETS
                 for up in config.ROW_PLACE_UP for tilt in (0.0, 10.0, -10.0)]
    else:                                                                  # 셋째: 두 캔 사이 위에서 놓아 내려앉힘
        a, b = cans
        um = ((a["u"] + a["r"]) + (b["u"] - b["r"])) / 2
        _, zc = _settle_center(a, b, r)
        tip = _tip_below(width)
        high = max(2 * c["r"] for c in cans) + config.ROW_FINGER_CLEAR + tip   # 손가락 끝이 두 캔 윗면 위
        center = max(zc + config.ROW_SETTLE_UP, high)
        spots = [(um, center - r - config.FRONT_RELEASE_CLEARANCE, 0.0, "settle", None)]
    for u, base, tilt, kind, wall_u in spots:
        for v in (0.0, 8.0, -8.0):
            if abs(v) + item.height / 2 > W / 2 - 1.0:
                continue
            x, y = to_xy(u, v)
            spot = Spot(x, y, 0, 0, 0, 0, base=base, du=2 * r, dv=item.height, rotated=True)
            rel = front_grasp.lying_release(spot, lying, None)
            for pose in (rel.pose, box_walls.turned(rel.pose)):
                pose = _tilted(pose, tilt, axis)
                if not box_walls.hand_fits(pose, width, config.ROW_HAND_MARGIN):
                    continue
                if not all(_clear_of(pose, ww, cans, item.height, config.ROW_CAN_CLEAR) for ww in (width, item.width)):
                    continue                                               # 손 · 손가락이 이미 놓은 캔에 닿음
                above = max(rel.above_z, box_walls.above_z(lying.height / 2))
                if not _reach(pp.arm, pose, above):
                    continue
                push = None
                if kind == "push":
                    push = _push_plan(pp.arm, u, wall_u, v, r, item.height, cans)
                    if push is None:
                        continue
                return {"pid": pid, "mode": "lying", "pose": pose, "above": above, "width": width, "spot": spot,
                        "row": kind, "u": u, "v": v, "r": r, "push": push, "drop": base}
    return None


def place_row(pp, pid, item, plan, name):
    """row_plan 대로 놓고 (첫째는 벽까지 밀고) 기록 — 놓기 전 실패는 MotionError (쥔 채), 놓은 뒤 실패는 RuntimeError"""
    from robot.robot_arm import MotionError
    arm = pp.arm
    kind, u, r = plan["row"], plan["u"], plan["r"]
    word = {"push": f"{len(pp.row) + 1}째 — 놓고 벽까지 밂", "settle": f"셋째 — 두 캔 사이 위 {plan['drop']:.0f}mm 에서 놓아 내려앉힘"}[kind]
    print(f"    [row] {name} 을(를) 한 줄로 눕혀 놓습니다 ({word}) 상자 u {u:+.0f}mm, "
          f"벽까지 손 {box_walls.hand_gap(box_walls.pose_T(plan['pose']), plan['width']):.0f}mm")
    pp._box_hold(item, True)
    arm.place(plan["pose"], slow=item.fragile, above_z=plan["above"], joint_approach=True, via_z=plan["above"] + 20.0,
              release_width=plan["width"])
    if kind == "push":
        p = plan["push"]
        try:
            arm.gripper.open_to(0.0)                                       # 손가락을 닫아 얇게
            arm.movejx(p["above_start"])
            arm.movel(p["start"])
            arm.movel(p["end"])
            arm.movel(p["above_end"])
            u = p["u_end"]
            print(f"    [row] 닫은 손가락으로 캔을 벽까지 밀었습니다 (u {plan['u']:+.0f} → {u:+.0f}, {p['how']})")
        except MotionError as e:
            print(f"    [row] ⚠️ 캔을 벽까지 밀지 못했습니다 — {e} (캔은 u {plan['u']:+.0f} 에 그대로)")
            try:
                now = arm.current_posx()
                arm.movel(now[:2] + [max(now[2], p['above_start'][2])] + now[3:])
            except MotionError as stop:
                raise RuntimeError(f"캔을 밀다 멈춤 (손을 올리지 못함): {stop}") from stop
    x, y = to_xy(u, plan["v"])
    rec = Placed(item.pid, x, y, 2 * r, item.height, 0.0, 2 * r, item.weight, item.fragile, stackable=False)
    pp.placed.append(rec)
    pp.row.append({"pid": pid, "u": u, "v": plan["v"], "r": r, "placed": rec})
    if kind == "settle":                                                   # 셋이 한 층으로: 양 끝은 벽에, 가운데는 사이에
        a, m, b = sorted(pp.row, key=lambda c: c["u"])
        L = config.BASKET_SIZE[0]
        ua, ub = -L / 2 + a["r"], L / 2 - b["r"]
        for c, uu in ((a, ua), (b, ub), (m, ((ua + a["r"]) + (ub - b["r"])) / 2)):
            c["u"] = uu
            c["placed"].x, c["placed"].y = to_xy(uu, c["v"])
            c["placed"].base, c["placed"].top = 0.0, 2 * c["r"]
        print(f"    [row] 셋째 캔이 두 캔 사이로 내려앉음 (u {ua:+.0f} / {m['u']:+.0f} / {ub:+.0f}) — 실물에서는 상자를 눈으로 확인")


# ------------------------------------------------------------------ 탁자에 놓고 위에서 다시 잡기
def regrasp_h(item):
    """위에서 다시 쥘 때 TCP 높이 (상품 바닥에서)"""
    h = config.REGRASP_GRASP_H.get(item.pid)
    return float(h) if h is not None else max(item.height - config.PICK_DEPTH, config.MIN_GRASP_ABOVE_FLOOR)


def top_item(item):
    """다시 잡은 뒤의 상품 (위에서 쥔 상품처럼 — 손가락 자리 검사 · 쌓기 규칙)"""
    return Item(item.pid, item.weight, item.length, item.width, item.height, item.fragile, False)


def regrasp_allowed(arm):
    """실제 팔은 다시 잡는 곳을 티칭해야 함 (예시 좌표 탁자 위에 무엇이 있을지 모름)"""
    return config.REGRASP and (getattr(arm, "dr", None) is None or config.STAGE_TAUGHT)


def place_regrasp(pp, pid, item, spot, name):
    """정면으로 쥔 상품 → 탁자에 세워 놓기 → 위에서 다시 쥐기 → 상자에 수직으로 놓기"""
    from robot.robot_arm import MotionError
    arm = pp.arm
    sx, sy, tz = (float(v) for v in config.STAGE_SPOT[:3])
    gh = pp.held_grasp_h if pp.held_grasp_h is not None else item.height / 2
    d = front_grasp.reachable_dirs(sx, sy, pp.held_dir)[0]
    put = front_grasp.level_pose([sx, sy, tz + config.STAGE_CLEARANCE + gh], d)
    hang = put[2] + max(item.height - gh, 0.0) + 60.0                     # 상품 윗부분 · 손이 탁자 물건 위로
    above = list(put)
    above[2] = hang
    print(f"    [regrasp] {name}: 상자에 넣을 방법이 없어 탁자 ({sx:.0f}, {sy:.0f}) 에 세워 놓고 위에서 다시 잡습니다")
    pp._box_hold(item, True)
    now = arm.current_posx()
    if now[2] < hang:
        arm.movel(now[:2] + [hang] + now[3:], slow=item.fragile)
    arm.movejx(above, slow=item.fragile)
    arm.movel(put, slow=item.fragile)
    arm.gripper.open_to(min(item.width + 20.0, config.GRIPPER_OPEN))     # 여기서부터 손에 없음 — 실패하면 RuntimeError
    if getattr(arm, "guard", None) is not None:
        arm.guard.held = arm.guard.width = None
    pp.held_front, pp.held_grasp_h, pp.held_dir = False, None, None
    try:
        back = list(put)
        back[0] -= d[0] * config.STAGE_BACK
        back[1] -= d[1] * config.STAGE_BACK
        arm.movel(back)
        arm.movel(back[:2] + [hang] + back[3:])
        top = top_item(item)
        h = regrasp_h(item)
        grasp = [sx, sy, tz + h, 0.0, 180.0, 0.0]
        if hasattr(arm, "target_item"):                                    # 가상 팔: 쥘 상품 (그림 · 들고 가기)
            T = np.eye(4)
            T[:3, 3] = [sx, sy, tz + item.height / 2]
            arm.target_item = dict(pid=pid, length=item.length, width=item.width, height=item.height,
                                   grip_width=item.width, T_world=T)
        print(f"    [regrasp] {name}: 위에서 다시 쥡니다 (바닥 위 {h:.0f}mm)")
        if not arm.pick(grasp, (0.0, 0.0, -1.0), fragile=item.fragile, approach_dist=max(hang - grasp[2], config.APPROACH_DIST),
                        open_width=min(item.width + 16.0, config.GRIPPER_OPEN)):
            raise MotionError("그리퍼가 상품을 쥐지 못함")
    except MotionError as e:
        raise RuntimeError(f"{name}: 탁자에서 다시 잡기 실패 — {e} (상품은 다시 잡는 곳 ({sx:.0f}, {sy:.0f}) 에 있음)") from e
    eff = h + config.PICK_DEPTH                                            # _box_poses 는 'TCP = 윗면 - PICK_DEPTH' 로 계산 → 쥔 높이에 맞춘 높이
    pp._box_hold(top, False, eff)
    got = pp._box_choose(top, spot, "top", eff)
    if got is None:
        raise MotionError("다시 잡은 뒤 손이 상자 벽에 닿아 놓을 수 없음")
    pose, above_z, width = got
    print(f"    [regrasp] {name} 을(를) 상자 ({spot.x:.0f}, {spot.y:.0f}) 에 수직으로 놓습니다 "
          f"(벽까지 손 {box_walls.hand_gap(box_walls.pose_T(pose), width):.0f}mm)")
    arm.place(pose, slow=item.fragile, above_z=above_z, joint_approach=True, via_z=above_z + 20.0, release_width=width)
    pp.placed.append(Placed(item.pid, spot.x, spot.y, spot.du, spot.dv, spot.base, spot.base + item.height,
                            item.weight, item.fragile))
