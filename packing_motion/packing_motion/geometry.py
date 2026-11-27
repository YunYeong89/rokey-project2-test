"""LLM 담기 계획 → 로봇 목표 자세 변환과 계획 검사 (ROS 없이 동작하는 순수 파이썬 + numpy).

좌표계
- 봉투 좌표 (계획): 원점 = allowed_region의 (x_min, y_min, 바닥), x = 로봇 기준 왼쪽→오른쪽, y = 로봇에서 멀어지는 쪽,
  z = 위. position_mm은 배치된 상품 외접 직육면체의 중심 (packing_planning/prompts/planner_v2.txt).
- base 좌표: 로봇 base_link. 봉투 좌표 p → base = bag.origin_base_mm + Rz(bag.yaw_deg) · p.
- TCP: 손가락 끝. MoveIt은 ee_link(link_6, 플랜지)로 계획하므로 grip.tcp_offset_mm로 바꿉니다.

계획 JSON (packing_planning v1/v2 출력)
- {"status": "planned" | "infeasible", "reason", "steps": [{sequence, item_id, position_mm {x, y, z}, orientation,
  yaw_deg, layer, supported_by, assumed_dimensions_mm {width, depth, height} (v1)}], "item_properties": [...] (v2),
  "assumptions": [...]}. 실험 기록 파일(experiment_*.json)을 그대로 주면 그 안의 "plan"을 씁니다.
- 목록 키 "plan", position_mm·치수의 [x, y, z] 배열, status "feasible"도 받습니다.
"""

from dataclasses import dataclass, field
import json
import math

import numpy as np

OK_STATUS = ("planned", "feasible")
ORIENTATIONS = ("upright", "flat")
YAWS = (0, 90)


class PlanError(ValueError):
    """계획 JSON을 읽을 수 없음."""


@dataclass
class Item:
    sequence: int
    item_id: str
    layer: int
    position_mm: tuple          # 봉투 좌표 중심 (x, y, z)
    orientation: str            # upright | flat
    yaw_deg: float              # 0 | 90
    supported_by: list = field(default_factory=list)
    dims_mm: tuple = None       # default_orientation 기준 (width, depth, height)
    default_orientation: str = "upright"
    weight_g: float = None


@dataclass
class Plan:
    status: str
    reason: str
    items: list                 # Item, sequence 순
    assumptions: list = field(default_factory=list)


@dataclass
class Target:
    position: tuple             # base 좌표 (m)
    quat_xyzw: tuple


# ---------------------------------------------------------------- 회전

def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(rpy_deg):
    """고정축 roll(x) → pitch(y) → yaw(z) (URDF rpy와 같음)."""
    roll, pitch, yaw = rpy_deg
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def matrix_to_quat(m):
    """3x3 회전 행렬 → (x, y, z, w), w >= 0."""
    m = np.asarray(m, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = 2.0 * math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return tuple(float(v) for v in (q if q[3] >= 0 else -q))


def quat_to_matrix(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def zyz_to_matrix(zyz_deg):
    """두산 posx 회전 (rx, ry, rz) = Rz(rx) · Ry(ry) · Rz(rz)."""
    a, b, c = zyz_deg
    return rot_z(a) @ rot_y(b) @ rot_z(c)


def matrix_to_zyz(m, eps=1e-9):
    """3x3 → ZYZ 오일러 (deg). ry가 0 또는 180일 때(특이점)는 rz = 0으로 둡니다."""
    m = np.asarray(m, dtype=float)
    b = math.acos(max(-1.0, min(1.0, m[2, 2])))
    if math.sin(b) > eps:
        a = math.atan2(m[1, 2], m[0, 2])
        c = math.atan2(m[2, 1], -m[2, 0])
    elif m[2, 2] > 0:
        a, c = math.atan2(m[1, 0], m[0, 0]), 0.0
    else:
        a, c = math.atan2(-m[1, 0], -m[0, 0]), 0.0
    return [math.degrees(a), math.degrees(b), math.degrees(c)]


def transform(position, rotation):
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = position
    return t


def pose_of(t):
    """4x4 → (position tuple, quat tuple)."""
    return tuple(float(v) for v in t[:3, 3]), matrix_to_quat(t[:3, :3])


def pose_matrix(position, quat):
    return transform(position, quat_to_matrix(quat))


# ---------------------------------------------------------------- 계획 읽기

def _xyz(value, name):
    if isinstance(value, dict):
        try:
            return tuple(float(value[k]) for k in "xyz")
        except KeyError as e:
            raise PlanError(f"{name} is missing {e}") from None
    if isinstance(value, (list, tuple)) and len(value) == 3:
        return tuple(float(v) for v in value)
    raise PlanError(f"{name} must be {{x, y, z}} or [x, y, z], got {value!r}")


def _wdh(value, name):
    if value is None:
        return None
    if isinstance(value, dict):
        try:
            return tuple(float(value[k]) for k in ("width", "depth", "height"))
        except KeyError as e:
            raise PlanError(f"{name} is missing {e}") from None
    if isinstance(value, (list, tuple)) and len(value) == 3:
        return tuple(float(v) for v in value)
    raise PlanError(f"{name} must be {{width, depth, height}} or [w, d, h], got {value!r}")


def parse_plan(data):
    """JSON 문자열 또는 dict → Plan. 형식이 틀리면 PlanError."""
    if isinstance(data, (str, bytes)):
        try:
            data = json.loads(data)
        except json.JSONDecodeError as e:
            raise PlanError(f"plan is not valid JSON: {e}") from None
    if not isinstance(data, dict):
        raise PlanError("plan must be a JSON object")
    if isinstance(data.get("plan"), dict):  # packing_planning 실험 기록 파일
        data = data["plan"]
    steps = data.get("steps", data.get("plan"))
    if not isinstance(steps, list):
        raise PlanError('plan has no "steps" (or "plan") list')
    props = {p.get("item_id"): p for p in data.get("item_properties") or [] if isinstance(p, dict)}

    items = []
    for i, step in enumerate(steps):
        if not isinstance(step, dict):
            raise PlanError(f"step {i} is not an object")
        try:
            item_id = str(step["item_id"])
            prop = props.get(item_id, {})
            dims = step.get("assumed_dimensions_mm", prop.get("dimensions_mm"))
            items.append(Item(
                sequence=int(step["sequence"]),
                item_id=item_id,
                layer=int(step.get("layer", 1)),
                position_mm=_xyz(step["position_mm"], f"{item_id}.position_mm"),
                orientation=str(step.get("orientation", "upright")),
                yaw_deg=float(step.get("yaw_deg", 0)),
                supported_by=[str(s) for s in step.get("supported_by") or []],
                dims_mm=_wdh(dims, f"{item_id}.dimensions"),
                default_orientation=str(prop.get("default_orientation", "upright")),
                weight_g=step.get("assumed_weight_g", prop.get("weight_g"))))
        except KeyError as e:
            raise PlanError(f"step {i} is missing {e}") from None
        except (TypeError, ValueError) as e:
            if isinstance(e, PlanError):
                raise
            raise PlanError(f"step {i}: {e}") from None
    items.sort(key=lambda it: it.sequence)
    return Plan(status=str(data.get("status", "")), reason=str(data.get("reason", "")), items=items,
                assumptions=list(data.get("assumptions") or []))


# ---------------------------------------------------------------- 치수·자세

def rotated_dims(item):
    """orientation·yaw_deg를 반영한 봉투 좌표 [x, y, z] 길이 (mm).
    flat: 뒤로 눕혀 depth↔height (default_orientation이 flat인 봉지는 치수가 이미 flat 기준이라 그대로),
    yaw 90: x↔y."""
    if item.dims_mm is None:
        raise PlanError(f"{item.item_id} has no dimensions")
    w, d, h = item.dims_mm
    if item.orientation == "flat" and item.default_orientation != "flat":
        d, h = h, d
    if round(item.yaw_deg) % 180 == 90:
        w, d = d, w
    return [w, d, h]


def bag_to_base_mm(point_bag_mm, cfg):
    bag = cfg["bag"]
    return np.asarray(bag["origin_base_mm"], dtype=float) + rot_z(bag["yaw_deg"]) @ np.asarray(point_bag_mm, float)


def item_center_base(item, cfg):
    """상품 중심 (봉투 position_mm) → base 좌표 (mm)."""
    return bag_to_base_mm(item.position_mm, cfg)


def tcp_rotation(item, cfg):
    """놓는 자세 = Rz(bag_yaw + yaw_deg) · tcp_down."""
    return rot_z(cfg["bag"]["yaw_deg"] + item.yaw_deg) @ rpy_to_matrix(cfg["grip"]["tcp_down_rpy_deg"])


def place_targets(item, cfg):
    """(above, place) TCP 목표. position은 base 좌표 m, 자세는 tcp_rotation.
    place 높이 = 상품 윗면 - grip_from_top + drop_gap, above = place + approach_height (approach_height 참고)."""
    grip = cfg["grip"]
    x, y, z = item.position_mm
    top = z + rotated_dims(item)[2] / 2
    place_z = top - grip["grip_from_top_mm"] + grip["drop_gap_mm"]
    quat = matrix_to_quat(tcp_rotation(item, cfg))
    place = bag_to_base_mm([x, y, place_z], cfg) / 1000.0
    above = bag_to_base_mm([x, y, place_z + approach_height(item, cfg)], cfg) / 1000.0
    return Target(tuple(float(v) for v in above), quat), Target(tuple(float(v) for v in place), quat)


def approach_height(item, cfg):
    """place → above 높이 (mm) = max(approach_mm, 잡은 상품 바닥이 봉투 벽 윗면보다 above_wall_clearance_mm 위에 오는 높이).
    above가 벽 안쪽이면 자유 이동(move_free)이 벽 사이로 들어가야 하므로, 봉투 안은 항상 직선 이동으로만 들어갑니다."""
    grip, bag = cfg["grip"], cfg["bag"]
    bottom_at_place = item.position_mm[2] - rotated_dims(item)[2] / 2 + grip["drop_gap_mm"]
    clear_wall = bag["inner_mm"][2] + grip["above_wall_clearance_mm"] - bottom_at_place
    return max(grip["approach_mm"], clear_wall)


def tcp_offset_matrix(cfg):
    return transform(np.asarray(cfg["grip"]["tcp_offset_mm"], float) / 1000.0, np.eye(3))


def ee_pose_for_tcp(position, quat, cfg):
    """TCP 목표 → ee_link(link_6) 목표 (m, quat)."""
    return pose_of(pose_matrix(position, quat) @ np.linalg.inv(tcp_offset_matrix(cfg)))


def tcp_pose_for_ee(position, quat, cfg):
    """ee_link 자세 → TCP 자세 (m, quat)."""
    return pose_of(pose_matrix(position, quat) @ tcp_offset_matrix(cfg))


def placed_item_box(item, cfg):
    """놓은 상품의 충돌 상자: (size m, position m, quat) base 좌표, 축은 봉투 축."""
    size = tuple(v / 1000.0 for v in rotated_dims(item))
    center = tuple(float(v) for v in item_center_base(item, cfg) / 1000.0)
    return size, center, matrix_to_quat(rot_z(cfg["bag"]["yaw_deg"]))


def attached_item_pose(item, cfg):
    """잡은 상품 상자의 ee_link 기준 자세 (position m, quat). 놓는 순간(place)의 TCP와 상품 위치 관계로 계산합니다."""
    _, place = place_targets(item, cfg)
    ee = pose_matrix(*ee_pose_for_tcp(place.position, place.quat_xyzw, cfg))
    size, center, quat = placed_item_box(item, cfg)
    lifted = np.asarray(center) + [0.0, 0.0, cfg["grip"]["drop_gap_mm"] / 1000.0]
    return pose_of(np.linalg.inv(ee) @ pose_matrix(lifted, quat))


def bag_boxes(cfg):
    """봉투 바닥과 벽 4개: [(name, size m, position m, quat)] base 좌표."""
    bag = cfg["bag"]
    sx, sy, sz = bag["inner_mm"]
    c, t = bag["wall_clearance_mm"], bag["wall_thickness_mm"]
    x0, y0 = -c, -c                      # 안쪽 모서리 (봉투 좌표)
    cx, cy = x0 + sx / 2, y0 + sy / 2
    local = [  # (name, size mm, center 봉투 좌표 mm)
        ("bag_floor", (sx + 2 * t, sy + 2 * t, t), (cx, cy, -t / 2)),
        ("bag_wall_left", (t, sy + 2 * t, sz), (x0 - t / 2, cy, sz / 2)),
        ("bag_wall_right", (t, sy + 2 * t, sz), (x0 + sx + t / 2, cy, sz / 2)),
        ("bag_wall_front", (sx, t, sz), (cx, y0 - t / 2, sz / 2)),
        ("bag_wall_back", (sx, t, sz), (cx, y0 + sy + t / 2, sz / 2)),
    ]
    quat = matrix_to_quat(rot_z(bag["yaw_deg"]))
    return [(name, tuple(v / 1000.0 for v in size), tuple(float(v) for v in bag_to_base_mm(center, cfg) / 1000.0), quat)
            for name, size, center in local]


def to_posx(position_m, quat):
    """(m, quat) → 두산 posx [x, y, z (mm), rx, ry, rz (ZYZ deg)]."""
    return [float(v) * 1000.0 for v in position_m] + matrix_to_zyz(quat_to_matrix(quat))


def from_posx(posx):
    """두산 posx → (position m, quat)."""
    return tuple(float(v) / 1000.0 for v in posx[:3]), matrix_to_quat(zyz_to_matrix(posx[3:6]))


def gripper_footprint_at_place(item, cfg):
    """place 순간 그리퍼 몸통 상자(gripper_box_mm, link_6 기준 gripper_offset_mm)의 봉투 좌표 범위 (mm).
    (low[x, y, z], high[x, y, z])."""
    grip = cfg["grip"]
    _, place = place_targets(item, cfg)
    ee = pose_matrix(*ee_pose_for_tcp(place.position, place.quat_xyzw, cfg))
    half = np.asarray(grip["gripper_box_mm"], float) / 2000.0
    center = np.asarray(grip["gripper_offset_mm"], float) / 1000.0
    corners = np.array([center + half * [sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    base_mm = (ee[:3, :3] @ corners.T).T * 1000.0 + ee[:3, 3] * 1000.0
    bag = cfg["bag"]
    bag_mm = (rot_z(bag["yaw_deg"]).T @ (base_mm - np.asarray(bag["origin_base_mm"], float)).T).T
    return bag_mm.min(0), bag_mm.max(0)


# ---------------------------------------------------------------- 검사

def validate_plan(plan, cfg):
    """실행 전 검사. 문제 목록(문자열)을 돌려주고, 비어 있으면 통과입니다.
    plan은 Plan 또는 JSON 문자열/dict."""
    if not isinstance(plan, Plan):
        try:
            plan = parse_plan(plan)
        except PlanError as e:
            return [str(e)]
    errors = []
    if plan.status not in OK_STATUS:
        errors.append(f'status is "{plan.status}" (need one of {", ".join(OK_STATUS)})'
                      + (f": {plan.reason}" if plan.reason else ""))
        return errors
    if not plan.items:
        return ["plan has no steps"]

    sequences = [it.sequence for it in plan.items]
    if sequences != list(range(1, len(sequences) + 1)):
        errors.append(f"sequence must be 1..{len(sequences)} without gaps or duplicates, got {sequences}")
    ids = [it.item_id for it in plan.items]
    duplicates = sorted({i for i in ids if ids.count(i) > 1})
    if duplicates:
        errors.append(f"item_id used more than once: {duplicates}")

    order = {it.item_id: it.sequence for it in plan.items}
    region, tol = cfg["bag"]["allowed_region_mm"], cfg["bag"]["region_tolerance_mm"]
    grip_from_top = cfg["grip"]["grip_from_top_mm"]
    for it in plan.items:
        name = f"#{it.sequence} {it.item_id}"
        if it.orientation not in ORIENTATIONS:
            errors.append(f"{name}: orientation {it.orientation!r} is not one of {ORIENTATIONS}")
        if round(it.yaw_deg) not in YAWS:
            errors.append(f"{name}: yaw_deg {it.yaw_deg} is not one of {YAWS}")
        for support in it.supported_by:
            if support not in order:
                errors.append(f"{name}: supported_by {support} is not in the plan")
            elif order[support] >= it.sequence:
                errors.append(f"{name}: supported_by {support} (sequence {order[support]}) must be placed first")
        if it.layer > 1 and not it.supported_by:
            errors.append(f"{name}: layer {it.layer} but supported_by is empty")
        if it.dims_mm is None:
            errors.append(f"{name}: no dimensions (assumed_dimensions_mm or item_properties.dimensions_mm)")
            continue
        dims = rotated_dims(it)
        for axis, center, size in zip("xyz", it.position_mm, dims):
            low, high = center - size / 2, center + size / 2
            lo_lim, hi_lim = region[axis]
            if low < lo_lim - tol or high > hi_lim + tol:
                errors.append(f"{name}: {axis} {low:.0f}~{high:.0f} mm is outside allowed_region "
                              f"{lo_lim:.0f}~{hi_lim:.0f}")
        low, high = gripper_footprint_at_place(it, cfg)
        bag = cfg["bag"]
        c = bag["wall_clearance_mm"]
        if low[2] < bag["inner_mm"][2]:  # 그리퍼 몸통이 벽 윗면보다 내려감 → 안쪽 벽 안에 들어가야 함
            for k, axis in enumerate("xy"):
                inner = (-c, bag["inner_mm"][k] - c)
                if low[k] < inner[0] or high[k] > inner[1]:
                    errors.append(f"{name}: gripper body {axis} {low[k]:.0f}~{high[k]:.0f} mm hits the bag wall "
                                  f"(inner {inner[0]:.0f}~{inner[1]:.0f}) at place; move the item "
                                  f"{max(inner[0] - low[k], high[k] - inner[1]):.0f} mm inward")
        if dims[2] <= grip_from_top:
            errors.append(f"{name}: height {dims[2]:.0f} mm is not more than grip_from_top {grip_from_top:.0f} mm")
    return errors
