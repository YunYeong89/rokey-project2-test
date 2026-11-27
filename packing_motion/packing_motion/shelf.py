"""선반 (ROS 없이 numpy만): 상품을 선반 윗면에 늘어놓는 배치와 위에서 집는 목표.

- 선반은 base 좌표 상자 shelf.min_mm ~ max_mm (윗면 = max_mm z)로 근사합니다. 로봇 -Y 쪽 [실측].
- 상품은 sequence 순서대로 선반 x 방향으로 한 줄로 놓습니다. 봉투에 놓일 때와 같은 방향(base 기준 회전)으로
  두므로, 집을 때와 놓을 때 그리퍼-상품 관계가 같습니다 (다시 잡지 않음).
- 위 잡기: pick_above → (직선) pick → 닫기 → (직선) pick_above.
- 옆 잡기(원통 캔, geometry.is_side_grip): 그리퍼를 눕혀 선반 줄 방향(shelf.side_approach_xy, 기본 +x)으로
  pregrasp(캔 앞 side_grip.approach_mm) → (직선) pick → 닫기 → (직선) 위로 들어 올림.
  왼쪽(먼저 집은 자리)에서 다가가므로 그리퍼 몸통이 아직 남은 상품 위로 지나가지 않습니다.
"""

import numpy as np

from packing_motion import geometry as g


def shelf_rotation(item, cfg, center_mm=None):
    """선반에서 잡는 자세: 위 잡기는 놓을 때와 같은 자세, 옆 잡기는 로봇에서 선반 위 캔 쪽 수평 방향
    (배치 전이면 -Y). 원통이라 접근 방향이 달라도 잡은 모양은 같습니다."""
    if not g.is_side_grip(item, cfg):
        return g.tcp_rotation(item, cfg)
    return g.side_rotation(cfg["shelf"]["side_approach_xy"])


def _gripper_right_reach_x(item, cfg):
    """열린 그리퍼(open_width_mm)를 이 상품을 잡는 자세로 놓았을 때, 상품 중심에서 +x(아직 남은 상품 쪽)로
    뻗는 길이 (mm). 왼쪽(-x)은 먼저 집어 간 자리라 보지 않습니다."""
    model = g.gripper_model(cfg)
    vertices = model.collision_vertices(cfg["gripper_model"]["open_width_mm"])
    tip = g.fingertip_offset(g.closed_width(item, cfg), cfg)[:3, 3]
    rotation = shelf_rotation(item, cfg)
    local = (vertices - tip) @ rotation.T * 1000.0
    if g.is_side_grip(item, cfg):
        local = local + rotation[:, 2] * cfg["grip"]["side_grip"]["depth_mm"]
    return float(local[:, 0].max())


def shelf_layout(items, cfg):
    """{item_id: 선반 위 상품 중심 (base mm)}. 들어가지 않으면 ValueError."""
    shelf = cfg["shelf"]
    lo, hi = np.asarray(shelf["min_mm"], float), np.asarray(shelf["max_mm"], float)
    yaw = g.rot_z(cfg["bag"]["yaw_deg"])
    x = lo[0] + shelf["edge_margin_mm"]
    layout = {}
    for it in sorted(items, key=lambda i: i.sequence):
        dims = np.abs(yaw) @ np.asarray(g.rotated_dims(it), float)   # base 축 외접 길이
        x += dims[0] / 2
        layout[it.item_id] = np.array([x, (lo[1] + hi[1]) / 2, hi[2] + dims[2] / 2])
        x += max(dims[0] / 2, _gripper_right_reach_x(it, cfg)) + shelf["item_gap_mm"]
        if dims[1] > hi[1] - lo[1]:
            raise ValueError(f"{it.item_id} ({dims[1]:.0f} mm deep) does not fit the shelf depth "
                             f"{hi[1] - lo[1]:.0f} mm")
    if x - shelf["item_gap_mm"] > hi[0] - shelf["edge_margin_mm"]:
        raise ValueError(f"items need {x - shelf['item_gap_mm'] - lo[0] + shelf['edge_margin_mm']:.0f} mm of shelf "
                         f"(shelf.min_mm/max_mm x is {hi[0] - lo[0]:.0f} mm)")
    return layout


def shelf_item_pose(item, cfg, center_mm):
    """선반 위 상품의 (position m, quat): 봉투 안에서와 같은 base 회전."""
    return tuple(float(v) for v in np.asarray(center_mm) / 1000.0), g.matrix_to_quat(g.rot_z(cfg["bag"]["yaw_deg"]))


def pick_targets(item, cfg, center_mm, tallest_mm):
    """(pregrasp, pick, lifted) 손가락 끝 목표 (base m, quat).
    위 잡기: pick = 상품 윗면 - grip_from_top, pregrasp = lifted = pick 위 (잡은 상품 바닥이 선반 위 가장 높은
    상품보다 lift_clearance_mm 위). 옆 잡기: pick = 캔 높이 height_ratio, 손가락 끝이 중심축을 depth_mm 지남,
    pregrasp = pick에서 접근 방향 반대로 side_grip.approach_mm (같은 높이), lifted = pick 위."""
    shelf, grip = cfg["shelf"], cfg["grip"]
    height = g.rotated_dims(item)[2]
    bottom = center_mm[2] - height / 2
    lift = max(grip["approach_mm"], cfg["shelf"]["max_mm"][2] + tallest_mm + shelf["lift_clearance_mm"] - bottom)
    rotation = shelf_rotation(item, cfg, center_mm)
    quat = g.matrix_to_quat(rotation)
    if g.is_side_grip(item, cfg):
        side = grip["side_grip"]
        tip = np.asarray(center_mm, float) + rotation[:, 2] * side["depth_mm"]
        tip[2] = bottom + g.side_grip_height(item, cfg)
        pre = tip - rotation[:, 2] * side["approach_mm"]
    else:
        tip = np.array([center_mm[0], center_mm[1], center_mm[2] + height / 2 - grip["grip_from_top_mm"]], float)
        pre = tip + [0.0, 0.0, lift]
    lifted = tip + [0.0, 0.0, lift]
    as_target = lambda p: g.Target(tuple(float(v) / 1000.0 for v in p), quat)  # noqa: E731
    return as_target(pre), as_target(tip), as_target(lifted)


def pick_motion_targets(item, cfg, center_mm, tallest_mm):
    """pick_targets (pregrasp, pick, lifted)를 로봇에 보낼 컨트롤러 TCP 목표로
    (잡은 폭에서 손가락 끝이 목표에 오도록, geometry.motion_targets와 같음)."""
    width = g.closed_width(item, cfg)
    out = []
    for target in pick_targets(item, cfg, center_mm, tallest_mm):
        position, quat = g.pose_of(g.ee_for_fingertip(target, width, cfg) @ g.tcp_offset_matrix(cfg))
        out.append(g.Target(position, quat))
    return tuple(out)


def shelf_box(cfg):
    """선반 충돌 상자 (size m, position m, quat)."""
    lo, hi = np.asarray(cfg["shelf"]["min_mm"], float), np.asarray(cfg["shelf"]["max_mm"], float)
    return tuple((hi - lo) / 1000.0), tuple((hi + lo) / 2000.0), (0.0, 0.0, 0.0, 1.0)
