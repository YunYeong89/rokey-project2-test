"""geometry.py 단위 시험 (ROS 없이: python3 -m pytest test/test_geometry.py)."""

import copy
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from packing_motion import geometry as g

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "test" / "data" / "example_plan.json"


@pytest.fixture
def cfg():
    with open(ROOT / "config" / "packing.yaml") as f:
        c = yaml.safe_load(f)
    c["bag"]["origin_base_mm"] = [400.0, -150.0, 20.0]
    c["bag"]["yaw_deg"] = 0.0
    c["grip"].update(grip_from_top_mm=30.0, drop_gap_mm=10.0, approach_mm=100.0, above_wall_clearance_mm=20.0,
                     tcp_down_rpy_deg=[180.0, 0.0, 0.0], tcp_offset_mm=[0.0, 0.0, 180.0])
    return c


@pytest.fixture
def plan_dict():
    return json.loads(EXAMPLE.read_text())


def item(dims=(100, 60, 30), orientation="upright", yaw=0, position=(100, 100, 15), default="upright", **kw):
    return g.Item(sequence=kw.get("sequence", 1), item_id=kw.get("item_id", "a"), layer=kw.get("layer", 1),
                  position_mm=position, orientation=orientation, yaw_deg=yaw,
                  supported_by=kw.get("supported_by", []), dims_mm=dims, default_orientation=default)


# ---------------------------------------------------------------- rotated_dims

@pytest.mark.parametrize("orientation, yaw, expected", [
    ("upright", 0, [100, 60, 30]),
    ("upright", 90, [60, 100, 30]),
    ("flat", 0, [100, 30, 60]),    # depth ↔ height
    ("flat", 90, [30, 100, 60]),   # 그 다음 x ↔ y
])
def test_rotated_dims(orientation, yaw, expected):
    assert g.rotated_dims(item(orientation=orientation, yaw=yaw)) == expected


def test_rotated_dims_default_flat_bag_is_not_swapped_again():
    assert g.rotated_dims(item(dims=(150, 115, 55), orientation="flat", default="flat")) == [150, 115, 55]


# ---------------------------------------------------------------- place_targets

def test_place_targets_floor_item(cfg):
    # 콜라 66x66x122, 중심 z = 61 → 윗면 122. place = 122 - 30 + 10 = 102, 봉투 바닥 base z = 20 → 122 mm.
    coke = item(dims=(66, 66, 122), position=(70, 45, 61))
    above, place = g.place_targets(coke, cfg)
    assert place.position == pytest.approx((0.470, -0.105, 0.122))
    # above: 잡은 콜라 바닥(place에서 봉투 z 10)이 벽 윗면 250 + 20 위로 → place + 260 (approach 100보다 큼)
    assert above.position == pytest.approx((0.470, -0.105, 0.122 + 0.260))


def test_place_targets_second_layer_item(cfg):
    # 스팸(높이 55) 위 참치캔(높이 40): 중심 z = 55 + 20 = 75 → 윗면 95. place = 95 - 30 + 10 = 75 → base 95 mm.
    tuna = item(dims=(85, 85, 40), position=(150, 65, 75), layer=2, supported_by=["spam"])
    above, place = g.place_targets(tuna, cfg)
    assert place.position == pytest.approx((0.55, -0.085, 0.095))
    # 참치캔 바닥 at place = 55 + 10 = 65 → 벽 윗면 270까지 205
    assert above.position[2] == pytest.approx(0.095 + 0.205)
    # 놓는 순간 상품 바닥 = TCP + grip_from_top - 높이 = 지지면(55) + drop_gap(10)
    bottom_bag = (place.position[2] * 1000 - 20) + 30 - 40
    assert bottom_bag == pytest.approx(55 + 10)


def test_place_orientation_points_down_and_follows_yaw(cfg):
    _, place = g.place_targets(item(yaw=90), cfg)
    r = g.quat_to_matrix(place.quat_xyzw)
    assert r[:, 2] == pytest.approx([0, 0, -1], abs=1e-9)      # 툴 z축 아래
    assert r[:, 0] == pytest.approx([0, 1, 0], abs=1e-9)       # Rz(90)·Rx(180): 툴 x가 base x → y로 돎
    _, place0 = g.place_targets(item(yaw=0), cfg)
    assert g.quat_to_matrix(place0.quat_xyzw)[:, 0] == pytest.approx([1, 0, 0], abs=1e-9)


def test_approach_mm_wins_for_low_bag(cfg):
    cfg["bag"]["inner_mm"] = [320.0, 260.0, 60.0]   # 낮은 용기: 바닥 상품 바닥 10 → 60 + 20 - 10 = 70 < 100
    above, place = g.place_targets(item(dims=(66, 66, 122), position=(70, 45, 61)), cfg)
    assert above.position[2] - place.position[2] == pytest.approx(0.100)


# ---------------------------------------------------------------- bag_yaw

def test_bag_yaw_90_rotates_bag_coordinates(cfg):
    cfg["bag"]["yaw_deg"] = 90.0
    it = item(dims=(66, 66, 122), position=(45, 30, 61))
    # 봉투 x → base y, 봉투 y → base -x
    assert g.item_center_base(it, cfg) == pytest.approx([400 - 30, -150 + 45, 20 + 61])
    _, place = g.place_targets(it, cfg)
    r = g.quat_to_matrix(place.quat_xyzw)
    assert r[:, 0] == pytest.approx([0, 1, 0], abs=1e-9)  # 툴 x가 봉투 x(= base y)를 따라 돎
    assert r[:, 2] == pytest.approx([0, 0, -1], abs=1e-9)


def test_bag_boxes_follow_yaw(cfg):
    cfg["bag"]["yaw_deg"] = 90.0
    boxes = {name: (size, pos) for name, size, pos, _ in g.bag_boxes(cfg)}
    # 오른쪽 벽: 봉투 x = -10 + 320 + 2.5 = 312.5, y = -10 + 130 = 120 → base (400 - 120, -150 + 312.5)
    size, pos = boxes["bag_wall_right"]
    assert pos == pytest.approx((0.280, 0.1625, 0.020 + 0.125))
    assert size == pytest.approx((0.005, 0.270, 0.250))


# ---------------------------------------------------------------- 변환

def test_tcp_ee_round_trip(cfg):
    _, place = g.place_targets(item(yaw=90), cfg)
    ee = g.ee_pose_for_tcp(place.position, place.quat_xyzw, cfg)
    assert ee[0][2] == pytest.approx(place.position[2] + 0.180)  # 툴 z가 아래라 플랜지는 TCP 위
    back = g.tcp_pose_for_ee(*ee, cfg)
    assert back[0] == pytest.approx(place.position)


def test_attached_item_hangs_below_tcp(cfg):
    coke = item(dims=(66, 66, 122), position=(45, 45, 61))
    position, _ = g.attached_item_pose(coke, cfg)
    # 상품 중심 = TCP에서 (높이/2 - grip_from_top) = 31 mm 더 툴 z 방향, 플랜지에서는 180 + 31
    assert position == pytest.approx((0.0, 0.0, 0.211))


@pytest.mark.parametrize("posx", [
    [500.0, -100.0, 300.0, 0.0, 180.0, 0.0],
    [450.0, 20.0, 250.0, 90.0, 180.0, 0.0],
    [300.0, 200.0, 100.0, 30.0, 120.0, -45.0],
    [300.0, 200.0, 100.0, 10.0, 0.0, 0.0],
])
def test_posx_round_trip(posx):
    position, quat = g.from_posx(posx)
    again = g.to_posx(position, quat)
    assert again[:3] == pytest.approx(posx[:3])
    assert g.zyz_to_matrix(again[3:]) == pytest.approx(g.zyz_to_matrix(posx[3:]), abs=1e-9)


def test_to_posx_down_pose():
    quat = g.matrix_to_quat(g.rpy_to_matrix([180, 0, 0]))
    posx = g.to_posx((0.4, 0.0, 0.3), quat)
    assert posx[:3] == pytest.approx([400, 0, 300])
    assert g.zyz_to_matrix(posx[3:])[:, 2] == pytest.approx([0, 0, -1], abs=1e-9)


# ---------------------------------------------------------------- validate_plan

def test_example_plan_is_valid(cfg, plan_dict):
    assert g.validate_plan(plan_dict, cfg) == []
    plan = g.parse_plan(json.dumps(plan_dict))
    assert [it.item_id for it in plan.items] == ["coca_cola#1", "spam#1", "tuna_can#1", "jjolbyeong#1"]


def test_rejects_support_placed_later(cfg, plan_dict):
    steps = plan_dict["steps"]
    steps[1]["sequence"], steps[2]["sequence"] = 3, 2   # 참치캔(2층)이 스팸보다 먼저
    errors = g.validate_plan(plan_dict, cfg)
    assert any("supported_by spam#1" in e and "placed first" in e for e in errors)


def test_rejects_sequence_gap(cfg, plan_dict):
    plan_dict["steps"][3]["sequence"] = 7
    assert any("sequence must be" in e for e in g.validate_plan(plan_dict, cfg))


def test_rejects_item_outside_region(cfg, plan_dict):
    plan_dict["steps"][0]["position_mm"]["x"] = 20     # 콜라 폭 66 → x -13 ~ 53
    errors = g.validate_plan(plan_dict, cfg)
    assert any("coca_cola#1: x -13~53 mm is outside allowed_region" in e for e in errors)


def test_rejects_gripper_body_hitting_wall(cfg, plan_dict):
    # 그리퍼 몸통 120 mm(±60) → 콜라 중심 x 45면 몸통 -15 ~ 105, 안쪽 벽은 -10
    plan_dict["steps"][0]["position_mm"]["x"] = 45
    errors = g.validate_plan(plan_dict, cfg)
    assert errors == ["#1 coca_cola#1: gripper body x -15~105 mm hits the bag wall (inner -10~310) at place; "
                      "move the item 5 mm inward"]


def test_gripper_footprint_follows_yaw(cfg):
    low, high = g.gripper_footprint_at_place(item(dims=(66, 66, 122), position=(150, 120, 61), yaw=90), cfg)
    assert (high - low)[:2] == pytest.approx([70, 120])   # yaw 90이면 120 mm 폭이 봉투 y로
    assert low[2] == pytest.approx(122 - 30 + 10 + 50)      # place TCP + (180 - 130)


def test_rejects_item_above_fill_height(cfg, plan_dict):
    plan_dict["steps"][2]["position_mm"]["z"] = 190
    assert any("tuna_can#1: z" in e for e in g.validate_plan(plan_dict, cfg))


def test_rejects_infeasible_plan(cfg, plan_dict):
    plan_dict.update(status="infeasible", reason="too many items")
    errors = g.validate_plan(plan_dict, cfg)
    assert errors == ['status is "infeasible" (need one of planned, feasible): too many items']


def test_rejects_malformed_json(cfg):
    assert "not valid JSON" in g.validate_plan("{not json", cfg)[0]


def test_accepts_v1_format_and_experiment_record(cfg):
    v1 = {"status": "planned", "reason": "", "assumptions": [], "steps": [
        {"sequence": 1, "item_id": "spam_1", "product_id": "spam", "position_mm": {"x": 60, "y": 40, "z": 28},
         "orientation": "upright", "yaw_deg": 0, "layer": 1, "supported_by": [],
         "assumed_dimensions_mm": {"width": 100, "depth": 60, "height": 55}, "assumed_weight_g": 230, "reason": ""}]}
    assert g.validate_plan({"experiment": "x", "plan": v1}, cfg) == []
    alt = copy.deepcopy(v1)
    alt["status"] = "feasible"
    alt["plan"] = alt.pop("steps")
    alt["plan"][0]["position_mm"] = [60, 40, 28]
    assert g.validate_plan(alt, cfg) == []


def test_rejects_missing_dimensions(cfg, plan_dict):
    plan_dict.pop("item_properties")
    errors = g.validate_plan(plan_dict, cfg)
    assert len(errors) == 4 and all("no dimensions" in e for e in errors)


def test_quaternion_helpers_agree():
    r = g.rpy_to_matrix([10, -20, 30])
    assert g.quat_to_matrix(g.matrix_to_quat(r)) == pytest.approx(r, abs=1e-12)
    assert np.allclose(g.zyz_to_matrix(g.matrix_to_zyz(r)), r)
