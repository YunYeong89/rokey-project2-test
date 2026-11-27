"""선반 (ROS 없이 numpy만): 상품을 선반 윗면에 늘어놓는 배치와 위에서 집는 목표.

- 선반은 base 좌표 상자 shelf.min_mm ~ max_mm (윗면 = max_mm z)로 근사합니다. 로봇 -Y 쪽 [실측].
- 상품은 sequence 순서대로 선반 x 방향으로 한 줄로 놓습니다. 봉투에 놓일 때와 같은 방향(base 기준 회전)으로
  두므로, 집을 때와 놓을 때 그리퍼-상품 관계가 같습니다 (다시 잡지 않음).
- 집기는 위에서: pick_above → (직선) pick → 닫기 → (직선) pick_above.
  vision_project/pick.py는 -Y 방향 수평으로 옆에서 집는데, 그렇게 잡으면 봉투에 위에서 넣을 수 없어
  (다시 잡기 필요) 이 시뮬레이션은 위에서 집는 것으로 둡니다.
"""

import numpy as np

from packing_motion import geometry as g


def _gripper_half_span_x(item, cfg):
    """열린 그리퍼(open_width_mm)를 이 상품을 잡는 자세로 내렸을 때, 손가락 끝 기준 base x 반폭 (mm)."""
    model = g.gripper_model(cfg)
    vertices = model.collision_vertices(cfg["gripper_model"]["open_width_mm"])
    tip = g.fingertip_offset(g.closed_width(item, cfg), cfg)[:3, 3]
    local = (vertices - tip) @ g.tcp_rotation(item, cfg).T * 1000.0
    return float(np.abs(local[:, 0]).max())


def shelf_layout(items, cfg):
    """{item_id: 선반 위 상품 중심 (base mm)}. 들어가지 않으면 ValueError."""
    shelf = cfg["shelf"]
    lo, hi = np.asarray(shelf["min_mm"], float), np.asarray(shelf["max_mm"], float)
    yaw = g.rot_z(cfg["bag"]["yaw_deg"])
    x = lo[0] + shelf["edge_margin_mm"]
    layout = {}
    for it in sorted(items, key=lambda i: i.sequence):
        dims = np.abs(yaw) @ np.asarray(g.rotated_dims(it), float)   # base 축 외접 길이
        half = max(dims[0] / 2, _gripper_half_span_x(it, cfg))
        x += half
        layout[it.item_id] = np.array([x, (lo[1] + hi[1]) / 2, hi[2] + dims[2] / 2])
        x += half + shelf["item_gap_mm"]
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
    """(pick_above, pick) 손가락 끝 목표 (base m, quat).
    pick: 상품 윗면 - grip_from_top. pick_above: 잡은 상품 바닥이 선반 위 가장 높은 상품보다 lift_clearance_mm 위."""
    shelf, grip = cfg["shelf"], cfg["grip"]
    height = g.rotated_dims(item)[2]
    top = center_mm[2] + height / 2
    pick_z = top - grip["grip_from_top_mm"]
    bottom = center_mm[2] - height / 2
    lift = max(grip["approach_mm"], cfg["shelf"]["max_mm"][2] + tallest_mm + shelf["lift_clearance_mm"] - bottom)
    quat = g.matrix_to_quat(g.tcp_rotation(item, cfg))
    pick = (float(center_mm[0]) / 1000.0, float(center_mm[1]) / 1000.0, pick_z / 1000.0)
    above = (pick[0], pick[1], (pick_z + lift) / 1000.0)
    return g.Target(above, quat), g.Target(pick, quat)


def pick_motion_targets(item, cfg, center_mm, tallest_mm):
    """pick_targets를 로봇에 보낼 컨트롤러 TCP 목표로 (잡은 폭에서 손가락 끝이 목표에 오도록, geometry.motion_targets와 같음)."""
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
