"""shelf.py 시험 (ROS 없이)."""

import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from packing_motion import geometry as g
from packing_motion import shelf as sh

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def cfg():
    with open(ROOT / "config" / "packing.yaml") as f:
        return yaml.safe_load(f)


@pytest.fixture
def items():
    return g.parse_plan((ROOT / "test" / "data" / "example_plan.json").read_text()).items


def test_layout_puts_items_on_shelf_in_sequence(cfg, items):
    layout = sh.shelf_layout(items, cfg)
    lo, hi = np.array(cfg["shelf"]["min_mm"]), np.array(cfg["shelf"]["max_mm"])
    xs = [layout[it.item_id][0] for it in items]
    assert xs == sorted(xs)                                         # sequence 순서대로 x 증가
    for it in items:
        center, dims = layout[it.item_id], g.rotated_dims(it)
        assert center[2] - dims[2] / 2 == pytest.approx(hi[2])       # 선반 윗면에 놓임
        assert lo[1] < center[1] < hi[1] and lo[0] < center[0] < hi[0]


def test_neighbors_leave_room_for_open_fingers(cfg, items):
    """집는 순서(왼쪽부터)대로, 앞 상품을 집을 때 그리퍼가 +x로 뻗는 길이만큼 다음 상품이 떨어져 있음."""
    layout = sh.shelf_layout(items, cfg)
    for a, b in zip(items, items[1:]):
        gap = layout[b.item_id][0] - layout[a.item_id][0]
        need = sh._gripper_right_reach_x(a, cfg) + g.rotated_dims(b)[0] / 2
        assert gap >= need


def test_shelf_too_short_is_rejected(cfg, items):
    cfg["shelf"]["max_mm"][0] = cfg["shelf"]["min_mm"][0] + 300
    with pytest.raises(ValueError, match="of shelf"):
        sh.shelf_layout(items, cfg)


def test_pick_grasps_item_the_same_way_as_place(cfg, items):
    layout = sh.shelf_layout(items, cfg)
    tallest = max(g.rotated_dims(it)[2] for it in items)
    for it in items:
        pre, pick, lifted = sh.pick_targets(it, cfg, layout[it.item_id], tallest)
        _, place = g.place_targets(it, cfg)
        bottom = layout[it.item_id][2] - g.rotated_dims(it)[2] / 2
        if g.is_side_grip(it, cfg):
            # 옆 잡기: 툴 z 수평, 캔 높이 가운데, 다가가기 전 위치는 같은 높이에서 접근 반대로 approach_mm
            r = g.quat_to_matrix(pick.quat_xyzw)
            assert r[2, 2] == pytest.approx(0.0, abs=1e-9)
            assert pick.position[2] * 1000 == pytest.approx(bottom + 0.5 * g.rotated_dims(it)[2])
            back = (np.asarray(pick.position) - np.asarray(pre.position)) * 1000
            assert back == pytest.approx(r[:, 2] * cfg["grip"]["side_grip"]["approach_mm"])
        else:
            assert pick.quat_xyzw == pytest.approx(place.quat_xyzw)   # 같은 자세로 잡으므로 다시 잡을 필요 없음
            top = layout[it.item_id][2] + g.rotated_dims(it)[2] / 2
            assert pick.position[2] * 1000 == pytest.approx(top - cfg["grip"]["grip_from_top_mm"])
            assert pre.position == pytest.approx(lifted.position)
        # 들어 올린 상품 바닥이 선반 위 가장 높은 상품보다 lift_clearance 이상 위
        lift = (lifted.position[2] - pick.position[2]) * 1000
        assert bottom + lift >= cfg["shelf"]["max_mm"][2] + tallest + cfg["shelf"]["lift_clearance_mm"] - 1e-6


def test_pick_motion_target_puts_fingertip_on_pick(cfg, items):
    layout = sh.shelf_layout(items, cfg)
    for it in items:
        _, pick, _ = sh.pick_targets(it, cfg, layout[it.item_id], 122.0)
        _, command, _ = sh.pick_motion_targets(it, cfg, layout[it.item_id], 122.0)
        ee = g.pose_matrix(*g.ee_pose_for_tcp(command.position, command.quat_xyzw, cfg))
        tip = ee @ g.fingertip_offset(g.closed_width(it, cfg), cfg)
        assert tip[:3, 3] == pytest.approx(pick.position, abs=1e-9)


def test_shelf_does_not_overlap_bag(cfg):
    lo, hi = np.array(cfg["shelf"]["min_mm"]), np.array(cfg["shelf"]["max_mm"])
    boxes = g.bag_boxes(cfg)
    for name, size, position, _ in boxes:
        blo = np.array(position) * 1000 - np.array(size) * 500
        bhi = np.array(position) * 1000 + np.array(size) * 500
        assert np.any(bhi < lo) or np.any(blo > hi), name
