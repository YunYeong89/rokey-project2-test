"""상품 모양: 화면용(메시 + 색)과 충돌 검사용(CYLINDER / BOX) (ROS 없이 numpy만).

모양 고르기 (config items): products[상품 id] → shapes[계획 item_properties.shape] → box.
상품 id = item_id에서 '#1', '_1' 같은 번호를 뺀 것 (coca_cola#1 → coca_cola, spam_1 → spam).
계획 검사(겹침·영역·지지)는 여기와 상관없이 외접 직육면체(geometry.rotated_dims)로 합니다.
"""

from dataclasses import dataclass
import re

import numpy as np

from packing_motion import geometry as g


@dataclass
class Appearance:
    style: str
    color: tuple            # RGBA 0~1
    mesh: str               # meshes/items/<style>.stl
    nominal_mm: tuple       # 메시를 만든 치수 [width, depth, height]
    collision: str          # cylinder | box


def product_id(item_id):
    return re.sub(r"(#\d+|_\d+)$", "", item_id)


def appearance(item, cfg):
    items = cfg["items"]
    entry = items["products"].get(product_id(item.item_id))
    if entry is None and item.shape:
        entry = items["shapes"].get(item.shape)
    if entry is None:
        entry = "box"
    if isinstance(entry, str):
        entry = {"style": entry}
    style = items["styles"][entry["style"]]
    return Appearance(style=entry["style"], color=tuple(entry.get("color", style["color"])),
                      mesh=f"meshes/items/{entry['style']}.stl", nominal_mm=tuple(style["nominal_mm"]),
                      collision=style["collision"])


def item_rotation(item, cfg):
    """상품 자체 좌표(x = width, y = depth, z = height)의 base 회전: Rz(bag_yaw + yaw) · (flat이면 Rx(90))."""
    flat = item.orientation == "flat" and item.default_orientation != "flat"
    return g.rot_z(cfg["bag"]["yaw_deg"] + item.yaw_deg) @ (g.rot_x(90) if flat else np.eye(3))


def visual_pose(item, cfg):
    """화면용 메시: (position m, quat, scale [x, y, z]) 놓은 자리 base 좌표. 메시는 nominal_mm 크기라 비율로 늘림."""
    look = appearance(item, cfg)
    scale = tuple(float(a) / float(b) for a, b in zip(item.dims_mm, look.nominal_mm))
    center = tuple(float(v) for v in g.item_center_base(item, cfg) / 1000.0)
    return center, g.matrix_to_quat(item_rotation(item, cfg)), scale


def collision_shape(item, cfg):
    """충돌 검사용 단순 모양: (kind, dimensions, position m, quat) 놓은 자리 base 좌표.
    cylinder: dimensions = [height, radius] (축 = 상품 z), box: dimensions = 외접 상자 [x, y, z] (봉투 축)."""
    look = appearance(item, cfg)
    center = tuple(float(v) for v in g.item_center_base(item, cfg) / 1000.0)
    if look.collision == "cylinder":
        w, d, h = item.dims_mm
        return "cylinder", [h / 1000.0, max(w, d) / 2000.0], center, g.matrix_to_quat(item_rotation(item, cfg))
    size, center, quat = g.placed_item_box(item, cfg)
    size = list(size)
    if item.deformable:
        # 눌러 잡은 봉지: 놓은 뒤에도 손가락(release 폭) 사이에 끼어 있지 않도록 잡는 방향 폭을 줄입니다.
        # 실제 봉지는 손가락이 벌어지면 다시 부풀지만, 충돌 상자가 손가락을 감싸면 빠져나오는 경로를 못 찾습니다.
        limit = (g.release_width(item, cfg) - cfg["gripper_model"]["deformable_collision_clearance_mm"]) / 1000.0
        axis = int(np.argmax(np.abs(g.grip_axis_bag(item, cfg))))
        size[axis] = min(size[axis], limit)
    return "box", size, center, quat
