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
import re

import numpy as np

from packing_motion.gripper import gripper_model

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
    shape: str = None           # v2 item_properties.shape (box | cylinder | bag), 화면 모양 고를 때만 씀
    deformable: bool = False    # v2 item_properties.deformable: 눌러 잡을 수 있음 (deformable_squeeze_mm)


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


from packing_motion.geometry_core import (  # noqa: F401  (다른 모듈이 g.rot_z 등으로 씀)
    matrix_to_quat, matrix_to_zyz, pose_matrix, pose_of, quat_to_matrix, rot_x, rot_y, rot_z, rpy_to_matrix,
    transform, zyz_to_matrix)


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
                weight_g=step.get("assumed_weight_g", prop.get("weight_g")),
                shape=prop.get("shape"), deformable=bool(prop.get("deformable", False))))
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


def horizontal_dims(item):
    """yaw를 적용하기 전 (orientation만 반영) 수평 길이 (width 방향, depth 방향) mm."""
    w, d, h = item.dims_mm
    if item.orientation == "flat" and item.default_orientation != "flat":
        d, h = h, d
    return w, d


def grip_yaw_deg(item, cfg):
    """툴을 상품 yaw보다 더 돌리는 각도 (0 또는 90), grip.grip_across에 따라:
    - width: 0 (손가락이 상품 width 방향, 설계 초안)
    - narrower: depth가 width보다 좁으면 90 (좁은 수평 방향을 잡음)
    - auto: narrower 쪽부터 시도해, RG2로 잡을 수 있고 놓을 때 그리퍼가 봉투 벽에 닿지 않는 첫 방향.
      둘 다 안 되면 narrower 쪽 (validate_plan이 이유를 보고)."""
    forced = getattr(item, "_forced_grip_yaw", None)
    if forced is not None:
        return forced
    mode = cfg["grip"].get("grip_across", "width")
    if mode == "width" or item.dims_mm is None:
        return 0.0
    w, d = horizontal_dims(item)
    narrower = 90.0 if d < w else 0.0
    if mode != "auto":
        return narrower
    for candidate in (narrower, 90.0 - narrower):
        item._forced_grip_yaw = candidate
        try:
            if not grip_problems(item, cfg):
                return candidate
        finally:
            item._forced_grip_yaw = None
    return narrower


def grip_problems(item, cfg):
    """이 상품을 지금 잡는 방향으로 잡고 놓을 때의 문제 (RG2 폭, 그리퍼-봉투 벽). 빈 목록이면 문제 없음."""
    problems = []
    width, max_width = grip_width(item, cfg), gripper_model(cfg).max_width
    if width - squeeze(item, cfg) > max_width:
        hint = f", even squeezed by {squeeze(item, cfg):.0f} mm" if item.deformable else ""
        problems.append(f"{width:.0f} mm across the fingers is wider than the RG2 opening {max_width:.0f} mm{hint} "
                        "(rotate with yaw_deg or choose another item)")
        return problems
    low, high = gripper_footprint_at_place(item, cfg)
    bag = cfg["bag"]
    c = bag["wall_clearance_mm"]
    if bag.get("soft_walls"):  # 비닐봉투(바구니 없음): 그리퍼가 옆면을 밀고 지나가도 됨
        return problems
    if low[2] < bag["inner_mm"][2]:  # 그리퍼가 벽 윗면보다 내려감 → 안쪽 벽 안에 들어가야 함
        for k, axis in enumerate("xy"):
            inner = (-c, bag["inner_mm"][k] - c)
            if low[k] < inner[0] or high[k] > inner[1]:
                problems.append(f"gripper {axis} {low[k]:.0f}~{high[k]:.0f} mm hits the bag wall "
                                f"(inner {inner[0]:.0f}~{inner[1]:.0f}) at place; move the item "
                                f"{max(inner[0] - low[k], high[k] - inner[1]):.0f} mm inward")
    return problems


def product_id(item_id):
    """item_id에서 번호를 뺀 상품 id (coca_cola#1 → coca_cola, spam_1 → spam)."""
    return re.sub(r"(#\d+|_\d+)$", "", item_id)


def style_of(item, cfg):
    """상품 모양(style) 이름: items.products[상품 id] → items.shapes[계획 shape] → box."""
    items = cfg["items"]
    entry = items["products"].get(product_id(item.item_id))
    if entry is None and item.shape:
        entry = items["shapes"].get(item.shape)
    if entry is None:
        entry = "box"
    return entry if isinstance(entry, str) else entry["style"]


def gripper_below_axis_mm(cfg):
    """그리퍼를 눕혔을 때(옆 잡기) 툴 축 아래로 내려오는 깊이 (mm, RG2 충돌 메시, 열린 폭 기준)."""
    model = gripper_model(cfg)
    width = cfg["gripper_model"]["open_width_mm"]
    rotation = side_rotation((1.0, 0.0))
    points = (model.collision_vertices(width) - fingertip_offset(width, cfg)[:3, 3]) @ rotation.T
    return float(-points[:, 2].min() * 1000.0)


def side_grip_height(item, cfg):
    """옆 잡기 높이 (캔 바닥에서 mm) = max(height_ratio x 높이, 그리퍼가 바닥에 닿지 않는 높이).
    캔 윗면 아래 top_margin_mm를 넘으면 옆으로 잡을 수 없으므로 None."""
    side = cfg["grip"]["side_grip"]
    height = rotated_dims(item)[2]
    grip = max(side["height_ratio"] * height, gripper_below_axis_mm(cfg) + side["surface_clearance_mm"])
    return grip if grip <= height - side["top_margin_mm"] else None


def is_side_grip(item, cfg):
    """원통 캔(grip.side_grip.styles)은 그리퍼를 눕혀 옆에서 잡습니다 (선반·봉투 모두).
    접근 방향은 로봇에서 캔 쪽 방향에 수직인 수평 방향 (side_candidates).
    눕힌 그리퍼가 바닥에 닿지 않을 만큼 높은 캔만 (side_grip_height), 낮은 캔(참치캔 등)은 위에서 잡습니다."""
    side = cfg["grip"].get("side_grip") or {}
    if item.dims_mm is None or style_of(item, cfg) not in (side.get("styles") or []):
        return False
    return side_grip_height(item, cfg) is not None


def side_rotation(direction_xy):
    """옆 잡기 자세: 툴 z(접근 방향) = 수평 direction_xy, 툴 y = 아래, 손가락은 수평으로 접근 방향에 수직하게 벌어짐."""
    direction_xy = np.asarray(direction_xy, float)
    a = np.array([direction_xy[0], direction_xy[1], 0.0])
    a /= np.linalg.norm(a)
    y = np.array([0.0, 0.0, -1.0])
    x = np.cross(y, a)
    return np.column_stack([x, y, a])


def side_candidates(center_base_mm):
    """옆 잡기 접근 방향 후보: 로봇에서 상품 쪽 방향에 수직인 수평 방향 2개 (시계, 반시계).
    로봇 쪽이나 바깥쪽으로 그리퍼를 눕히면 손목이 로봇 몸체 가까이 와야 해서 M0609가 닿지 않습니다
    (가상 로봇 IK: 바깥쪽은 700~750 mm 이상에서만, 접선 방향은 350~650 mm에서 풀림)."""
    v = np.asarray(center_base_mm[:2], float)
    r = v / np.linalg.norm(v)
    return [np.array([r[1], -r[0]]), np.array([-r[1], r[0]])]


def side_direction(item, cfg):
    """봉투에 놓을 때 옆 잡기 접근 방향 (base 수평 단위 벡터). choose_side_directions가 정한 값, 없으면 첫 후보."""
    chosen = getattr(item, "_side_dir", None)
    return chosen if chosen is not None else side_candidates(item_center_base(item, cfg))[0]


def choose_side_directions(items, cfg):
    """옆 잡기 상품마다 접근 방향 후보 중 먼저 놓은 상품에 그리퍼가 닿지 않는 방향을 골라 둡니다 (계획 순서대로)."""
    for it in sorted(items, key=lambda i: i.sequence):
        if not is_side_grip(it, cfg):
            continue
        earlier = [o for o in items if o.sequence < it.sequence]
        candidates = side_candidates(item_center_base(it, cfg))
        it._side_dir = candidates[0]
        for candidate in candidates:
            it._side_dir = candidate
            if not grip_problems(it, cfg) and not gripper_hits_items(it, earlier, cfg):
                break
        else:
            it._side_dir = candidates[0]


def tcp_rotation(item, cfg):
    """놓는 자세. 위 잡기 = Rz(bag_yaw + yaw_deg + grip_yaw) · tcp_down,
    옆 잡기(원통 캔) = 로봇에서 상품 쪽 수평 방향으로 툴 z (side_rotation)."""
    if is_side_grip(item, cfg):
        return side_rotation(side_direction(item, cfg))
    yaw = cfg["bag"]["yaw_deg"] + item.yaw_deg + grip_yaw_deg(item, cfg)
    return rot_z(yaw) @ rpy_to_matrix(cfg["grip"]["tcp_down_rpy_deg"])


def place_targets(item, cfg):
    """(above, place) TCP 목표. position은 base 좌표 m, 자세는 tcp_rotation.
    place 높이 = 상품 윗면 - grip_from_top + drop_gap, above = place + approach_height (approach_height 참고)."""
    grip = cfg["grip"]
    x, y, z = item.position_mm
    if is_side_grip(item, cfg):  # 옆 잡기: 캔 높이의 height_ratio에서, 손가락 끝이 중심축을 depth_mm 지나도록
        side = grip["side_grip"]
        height = rotated_dims(item)[2]
        tip_z = z - height / 2 + side_grip_height(item, cfg) + grip["drop_gap_mm"]
        rotation = tcp_rotation(item, cfg)
        quat = matrix_to_quat(rotation)
        tip = item_center_base(item, cfg) + rotation[:, 2] * side["depth_mm"]
        tip[2] = bag_to_base_mm([x, y, tip_z], cfg)[2]
        above = tip + [0.0, 0.0, approach_height(item, cfg)]
        return (Target(tuple(float(v) for v in above / 1000.0), quat),
                Target(tuple(float(v) for v in tip / 1000.0), quat))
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
    """놓은 상품의 외접 상자: (size m, position m, quat) base 좌표, 축은 봉투 축."""
    size = tuple(v / 1000.0 for v in rotated_dims(item))
    center = tuple(float(v) for v in item_center_base(item, cfg) / 1000.0)
    return size, center, matrix_to_quat(rot_z(cfg["bag"]["yaw_deg"]))


# ---------------------------------------------------------------- 그리퍼 (RG2 모델)

def grip_width(item, cfg):
    """손가락이 벌어지는 방향의 상품 폭 (mm) = 잡을 때 RG2 명령 폭 + grip_squeeze_mm.
    놓는 자세에서 손가락 방향(link_6 → base → 봉투)으로 외접 상자를 잰 길이입니다."""
    if is_side_grip(item, cfg):  # 원통을 옆에서: 지름
        w, d = horizontal_dims(item)
        return float(max(w, d))
    return float(np.abs(grip_axis_bag(item, cfg)) @ np.asarray(rotated_dims(item), float))


def grip_axis_bag(item, cfg):
    """놓는 자세에서 손가락이 벌어지는 방향 (봉투 좌표 단위 벡터)."""
    axis_base = tcp_rotation(item, cfg) @ gripper_model(cfg).opening_axis()
    return rot_z(cfg["bag"]["yaw_deg"]).T @ axis_base


def squeeze(item, cfg):
    """잡을 때 상품 폭보다 덜 벌리는 양 (mm): 변형 상품(봉지)은 deformable_squeeze_mm까지 눌러 잡고
    (RG2 최대 벌림을 넘는 만큼만), 나머지는 grip_squeeze_mm."""
    gm = cfg["gripper_model"]
    if item.deformable:
        over = grip_width(item, cfg) - gripper_model(cfg).max_width
        return max(gm["grip_squeeze_mm"], min(gm["deformable_squeeze_mm"], over))
    return gm["grip_squeeze_mm"]


def closed_width(item, cfg):
    """잡은 뒤 손가락 폭 (mm): RG2 명령 폭 = 상품 폭 - squeeze (화면·충돌 모양도 같은 값)."""
    return gripper_model(cfg).clamp_width(grip_width(item, cfg) - squeeze(item, cfg))


def release_width(item, cfg):
    """놓은 뒤 손가락 폭 (mm): release_margin_mm이 null이면 open_width_mm (RG.open_gripper)."""
    margin = cfg["gripper_model"]["release_margin_mm"]
    model = gripper_model(cfg)
    if margin is None:
        return model.clamp_width(cfg["gripper_model"]["open_width_mm"])
    return model.clamp_width(grip_width(item, cfg) + margin)


def fingertip_offset(width_mm, cfg):
    """link_6 → 손가락 끝 4x4 at this opening. 벌림에 따라 손가락 끝 높이가 바뀝니다 (RG2 평행 링크)."""
    return gripper_model(cfg).fingertip_offset(width_mm)


def ee_for_fingertip(target, width_mm, cfg):
    """손가락 끝 목표 → link_6 4x4."""
    return pose_matrix(target.position, target.quat_xyzw) @ np.linalg.inv(fingertip_offset(width_mm, cfg))


def motion_targets(item, cfg):
    """(above, place)를 로봇에 보낼 TCP(컨트롤러 TCP = link_6 + tcp_offset_mm) 목표로 바꿉니다.
    상품을 잡은 폭에서 실제 손가락 끝이 place_targets 위치에 오도록 link_6를 정하고, 그 link_6 자세의
    컨트롤러 TCP를 돌려줍니다 (MoveIt은 다시 link_6로, DRL은 그대로 posx로 씀)."""
    width = closed_width(item, cfg)
    out = []
    for target in place_targets(item, cfg):
        position, quat = pose_of(ee_for_fingertip(target, width, cfg) @ tcp_offset_matrix(cfg))
        out.append(Target(position, quat))
    return tuple(out)


def attached_item_pose(item, cfg):
    """잡은 상품(외접 상자 중심, 봉투 축)의 link_6 기준 자세 (position m, quat).
    놓는 순간(place)의 손가락 끝과 상품 위치 관계로 계산합니다."""
    _, place = place_targets(item, cfg)
    ee = ee_for_fingertip(place, closed_width(item, cfg), cfg)
    _, center, quat = placed_item_box(item, cfg)
    lifted = np.asarray(center) + [0.0, 0.0, cfg["grip"]["drop_gap_mm"] / 1000.0]
    return pose_of(np.linalg.inv(ee) @ pose_matrix(lifted, quat))


def held_pose(item, cfg, position, quat):
    """놓을 위치 기준 자세(position, quat, base) → 같은 물체를 잡고 있을 때의 link_6 기준 자세.
    화면용 메시·충돌 원통처럼 외접 상자와 축이 다른 모양에 씁니다."""
    _, place = place_targets(item, cfg)
    ee = ee_for_fingertip(place, closed_width(item, cfg), cfg)
    lifted = np.asarray(position, float) + [0.0, 0.0, cfg["grip"]["drop_gap_mm"] / 1000.0]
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


def gripper_points_at_place(item, cfg):
    """place 순간 RG2 충돌 메시 꼭짓점 (봉투 좌표 mm, (N, 3)), 잡은 폭과 놓은 뒤 폭 둘 다."""
    _, place = place_targets(item, cfg)
    model = gripper_model(cfg)
    ee = ee_for_fingertip(place, closed_width(item, cfg), cfg)
    vertices = np.vstack([model.collision_vertices(w) for w in (closed_width(item, cfg), release_width(item, cfg))])
    base_mm = (vertices @ ee[:3, :3].T + ee[:3, 3]) * 1000.0
    bag = cfg["bag"]
    return (rot_z(bag["yaw_deg"]).T @ (base_mm - np.asarray(bag["origin_base_mm"], float)).T).T


def gripper_hits_items(item, earlier, cfg, margin_mm=1.0):
    """place 순간 그리퍼가 먼저 놓은 상품(외접 상자)에 닿으면 그 item_id 목록."""
    points = gripper_points_at_place(item, cfg)
    hits = []
    for other in earlier:
        if other.dims_mm is None:
            continue
        half = np.asarray(rotated_dims(other), float) / 2 - margin_mm
        inside = np.all(np.abs(points - np.asarray(other.position_mm, float)) < half, axis=1)
        if inside.any():
            hits.append(other.item_id)
    return hits


def gripper_footprint_at_place(item, cfg, width_mm=None):
    """place 순간 RG2 충돌 메시 전체의 봉투 좌표 범위 (mm): (low[x, y, z], high[x, y, z]).
    width_mm을 주지 않으면 잡은 폭(closed)과 놓은 뒤 폭(release) 둘 다 포함합니다 (놓을 때 봉투 안에서 벌어짐)."""
    _, place = place_targets(item, cfg)
    model = gripper_model(cfg)
    ee = ee_for_fingertip(place, closed_width(item, cfg), cfg)  # 놓는 동안 link_6는 그대로
    widths = [width_mm] if width_mm is not None else [closed_width(item, cfg), release_width(item, cfg)]
    vertices = np.vstack([model.collision_vertices(w) for w in widths])
    base_mm = (vertices @ ee[:3, :3].T + ee[:3, 3]) * 1000.0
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
    choose_side_directions(plan.items, cfg)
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
        problems = grip_problems(it, cfg)
        errors += [f"{name}: {p}" for p in problems]
        if not problems:
            earlier = [o for o in plan.items if o.sequence < it.sequence]
            for other in gripper_hits_items(it, earlier, cfg):
                errors.append(f"{name}: gripper hits {other} (placed earlier) while placing; "
                              "place the taller item later or leave more room along the fingers")
        if dims[2] <= grip_from_top and not is_side_grip(it, cfg):
            errors.append(f"{name}: height {dims[2]:.0f} mm is not more than grip_from_top {grip_from_top:.0f} mm")
    return errors
