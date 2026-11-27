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
    # 시험용 봉투는 config 기본값과 상관없이 고정 (container_config.json prototype 320x260x250)
    c["bag"].update(origin_base_mm=[400.0, -150.0, 20.0], yaw_deg=0.0, inner_mm=[320.0, 260.0, 250.0],
                    allowed_region_mm={"x": [0.0, 300.0], "y": [0.0, 240.0], "z": [0.0, 200.0]})
    c["grip"]["grip_across"] = "auto"
    c["gripper_model"]["release_margin_mm"] = 20.0
    c["bag"]["soft_walls"] = False             # 벽 검사를 보는 시험은 단단한 벽으로
    c["grip"]["side_grip"]["styles"] = []      # 위 잡기 시험 (옆 잡기는 아래 따로)
    c["grip"].update(grip_from_top_mm=30.0, drop_gap_mm=10.0, approach_mm=100.0, above_wall_clearance_mm=20.0,
                     tcp_down_rpy_deg=[180.0, 0.0, 0.0])
    return c


@pytest.fixture
def plan_dict():
    return json.loads(EXAMPLE.read_text())


def step(plan_dict, item_id):
    """예시 계획에서 item_id의 단계."""
    return next(s for s in plan_dict["steps"] if s["item_id"] == item_id)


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
    cfg["grip"]["grip_across"] = "width"   # 설계 초안 그대로: 자세 = Rz(bag_yaw + yaw_deg)·tcp_down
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
    cfg["grip"]["grip_across"] = "width"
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
    tcp_z = cfg["grip"]["tcp_offset_mm"][2] / 1000.0
    assert ee[0][2] == pytest.approx(place.position[2] + tcp_z)  # 툴 z가 아래라 플랜지는 TCP 위
    back = g.tcp_pose_for_ee(*ee, cfg)
    assert back[0] == pytest.approx(place.position)


def test_attached_item_hangs_below_tcp(cfg):
    coke = item(dims=(66, 66, 122), position=(45, 45, 61))
    position, _ = g.attached_item_pose(coke, cfg)
    # 상품 중심 = 손가락 끝(66 mm로 닫았을 때)에서 (높이/2 - grip_from_top) = 31 mm 더 툴 z 방향
    tip = g.fingertip_offset(66.0, cfg)[2, 3]
    assert position == pytest.approx((0.0, 0.0, tip + 0.031))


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
    assert [it.item_id for it in plan.items] == ["spam#1", "tuna_can#1", "coca_cola#1", "jjolbyeong#1"]


def test_rejects_support_placed_later(cfg, plan_dict):
    step(plan_dict, "spam#1")["sequence"], step(plan_dict, "tuna_can#1")["sequence"] = 2, 1  # 참치캔(2층)이 스팸보다 먼저
    errors = g.validate_plan(plan_dict, cfg)
    assert any("supported_by spam#1" in e and "placed first" in e for e in errors)


def test_rejects_sequence_gap(cfg, plan_dict):
    plan_dict["steps"][3]["sequence"] = 7
    assert any("sequence must be" in e for e in g.validate_plan(plan_dict, cfg))


def test_rejects_item_outside_region(cfg, plan_dict):
    step(plan_dict, "coca_cola#1")["position_mm"]["x"] = 20     # 콜라 폭 66 → x -13 ~ 53
    errors = g.validate_plan(plan_dict, cfg)
    assert any("coca_cola#1: x -13~53 mm is outside allowed_region" in e for e in errors)


def test_rejects_gripper_hitting_wall(cfg, plan_dict):
    # 콜라를 놓고 86 mm(66 + 20)로 벌리면 RG2는 콜라 중심 ±67 mm. 손가락을 봉투 x로 고정하고(narrower)
    # x 50으로 옮기면 안쪽 벽 -10을 넘음 (auto면 손가락을 y로 돌려 피함)
    cfg["grip"]["grip_across"] = "narrower"
    step(plan_dict, "coca_cola#1")["position_mm"]["x"] = 50
    errors = g.validate_plan(plan_dict, cfg)
    assert any(e.startswith("#3 coca_cola#1: gripper x -17~") for e in errors) and "hits the bag wall (inner -10~310)" in errors[0]


def test_gripper_footprint_follows_yaw(cfg):
    coke = dict(dims=(66, 66, 122), position=(150, 120, 61))
    low0, high0 = g.gripper_footprint_at_place(item(yaw=0, **coke), cfg)
    low9, high9 = g.gripper_footprint_at_place(item(yaw=90, **coke), cfg)
    assert (high9 - low9)[:2] == pytest.approx((high0 - low0)[1::-1])  # yaw 90이면 x·y 폭이 바뀜
    assert (high0 - low0)[0] > 130 > (high0 - low0)[1]                    # 손가락이 봉투 x로 벌어짐 (86 + 손가락)
    assert low0[2] == pytest.approx(122 - 30 + 10)                        # 가장 낮은 점 = 손가락 끝 = place TCP


def test_rejects_item_above_fill_height(cfg, plan_dict):
    step(plan_dict, "tuna_can#1")["position_mm"]["z"] = 190
    assert any("tuna_can#1: z" in e for e in g.validate_plan(plan_dict, cfg))


def test_rejects_infeasible_plan(cfg, plan_dict):
    plan_dict.update(status="infeasible", reason="too many items")
    errors = g.validate_plan(plan_dict, cfg)
    assert errors == ['status is "infeasible" (need one of planned, feasible): too many items']


def test_rejects_malformed_json(cfg):
    assert "not valid JSON" in g.validate_plan("{not json", cfg)[0]


def test_accepts_v1_format_and_experiment_record(cfg):
    v1 = {"status": "planned", "reason": "", "assumptions": [], "steps": [
        {"sequence": 1, "item_id": "spam_1", "product_id": "spam", "position_mm": {"x": 150, "y": 120, "z": 28},
         "orientation": "upright", "yaw_deg": 0, "layer": 1, "supported_by": [],
         "assumed_dimensions_mm": {"width": 100, "depth": 60, "height": 55}, "assumed_weight_g": 230, "reason": ""}]}
    assert g.validate_plan({"experiment": "x", "plan": v1}, cfg) == []
    alt = copy.deepcopy(v1)
    alt["status"] = "feasible"
    alt["plan"] = alt.pop("steps")
    alt["plan"][0]["position_mm"] = [150, 120, 28]
    assert g.validate_plan(alt, cfg) == []


def test_rejects_missing_dimensions(cfg, plan_dict):
    plan_dict.pop("item_properties")
    errors = g.validate_plan(plan_dict, cfg)
    assert len(errors) == 4 and all("no dimensions" in e for e in errors)


def test_quaternion_helpers_agree():
    r = g.rpy_to_matrix([10, -20, 30])
    assert g.quat_to_matrix(g.matrix_to_quat(r)) == pytest.approx(r, abs=1e-12)
    assert np.allclose(g.zyz_to_matrix(g.matrix_to_zyz(r)), r)


# ---------------------------------------------------------------- RG2 모델

def test_rg2_width_angle_round_trip(cfg):
    model = g.gripper_model(cfg)
    assert 100 < model.max_width < 110 and model.min_width == pytest.approx(0.0, abs=1.0)
    for width in (10.0, 40.0, 66.0, 100.0):
        assert model.width_for_angle(model.angle_for_width(width)) == pytest.approx(width, abs=0.3)
    # 닫을수록 손가락 끝이 아래(장착면에서 멀리)로 내려감 (평행 링크)
    assert model.tip_height(20.0) > model.tip_height(60.0) > model.tip_height(100.0)


def test_fingertip_matches_tcp_offset_at_reference_width(cfg):
    ref = cfg["gripper_model"]["tcp_reference_width_mm"]
    tip = g.fingertip_offset(ref, cfg)[:3, 3] * 1000.0
    assert tip == pytest.approx(cfg["grip"]["tcp_offset_mm"], abs=0.5)


def test_mount_offset_must_match_tcp_offset(cfg):
    from packing_motion.gripper import Rg2Model
    cfg["gripper_model"]["mount_offset_mm"] = [0.0, 0.0, 20.0]
    with pytest.raises(ValueError, match="tcp_offset_mm"):
        Rg2Model(cfg["gripper_model"], cfg["grip"]["tcp_offset_mm"])
    cfg["gripper_model"]["mount_offset_mm"] = "auto"
    cfg["grip"]["tcp_offset_mm"] = [0.0, 0.0, 250.0]
    model = Rg2Model(cfg["gripper_model"], cfg["grip"]["tcp_offset_mm"])
    assert model.fingertip_offset(cfg["gripper_model"]["tcp_reference_width_mm"])[2, 3] == pytest.approx(0.250)


def test_grip_across_narrower_side(cfg):
    spam = item(dims=(100, 60, 55), position=(150, 120, 28))
    assert g.grip_width(spam, cfg) == pytest.approx(60)            # narrower: 60 mm 쪽을 잡음
    cfg["grip"]["grip_across"] = "width"
    assert g.grip_width(spam, cfg) == pytest.approx(100)


def test_deformable_bag_is_squeezed_rigid_box_is_rejected(cfg, plan_dict):
    assert g.validate_plan(plan_dict, cfg) == []                     # 쫄병스낵 115 mm → 104 mm로 눌러 잡음
    bag = g.parse_plan(plan_dict).items[3]
    assert g.closed_width(bag, cfg) == pytest.approx(g.gripper_model(cfg).max_width)
    for prop in plan_dict["item_properties"]:
        if prop["item_id"] == "jjolbyeong#1":
            prop["deformable"] = False
    errors = g.validate_plan(plan_dict, cfg)
    assert len(errors) == 1 and "wider than the RG2 opening" in errors[0]


def test_motion_target_puts_fingertip_on_place(cfg):
    coke = item(dims=(66, 66, 122), position=(70, 45, 61))
    _, place = g.place_targets(coke, cfg)
    _, command = g.motion_targets(coke, cfg)
    ee = g.pose_matrix(*g.ee_pose_for_tcp(command.position, command.quat_xyzw, cfg))  # 로봇이 가는 link_6
    tip = ee @ g.fingertip_offset(g.closed_width(coke, cfg), cfg)
    assert tip[:3, 3] == pytest.approx(place.position, abs=1e-9)


def test_release_width(cfg):
    coke = item(dims=(66, 66, 122), position=(70, 45, 61))
    assert g.release_width(coke, cfg) == pytest.approx(86.0)                  # 상품 폭 + release_margin_mm
    cfg["gripper_model"]["release_margin_mm"] = None
    assert g.release_width(coke, cfg) == pytest.approx(cfg["gripper_model"]["open_width_mm"])  # RG.open_gripper


def test_full_open_release_hits_the_neighbor(cfg):
    cfg["gripper_model"]["release_margin_mm"] = None   # 끝까지 벌리면(104 mm) 스팸 손가락이 옆 콜라에 닿음
    coke = item(dims=(66, 66, 122), position=(150, 60, 61), item_id="coca_cola#1", sequence=1)
    spam = item(dims=(60, 100, 55), position=(50, 60, 28), item_id="spam#1", sequence=2)
    assert g.gripper_hits_items(spam, [coke], cfg) == ["coca_cola#1"]
    cfg["gripper_model"]["release_margin_mm"] = 20.0   # 상품 폭 + 20 mm까지만 벌리면 닿지 않음
    assert g.gripper_hits_items(spam, [coke], cfg) == []


# ---------------------------------------------------------------- 좁은 봉투 (grip_across auto, 먼저 놓은 상품)

def narrow_bag(cfg):
    cfg["bag"].update(inner_mm=[100.0, 200.0, 200.0],
                      allowed_region_mm={"x": [0.0, 80.0], "y": [0.0, 180.0], "z": [0.0, 150.0]})
    cfg["gripper_model"]["release_margin_mm"] = 20.0


def test_auto_grip_turns_fingers_along_the_long_side_of_a_narrow_bag(cfg):
    narrow_bag(cfg)
    coke = item(dims=(66, 66, 122), position=(40, 90, 61))
    cfg["grip"]["grip_across"] = "narrower"                # 손가락이 봉투 x(100 mm)로 벌어져 벽에 닿음
    assert any("hits the bag wall" in p for p in g.grip_problems(coke, cfg))
    cfg["grip"]["grip_across"] = "auto"                    # 90° 돌려 봉투 y(200 mm)로
    assert g.grip_problems(coke, cfg) == [] and g.grip_yaw_deg(coke, cfg) == 90.0


def test_rejects_gripper_hitting_an_earlier_taller_item(cfg):
    narrow_bag(cfg)
    cfg["grip"]["grip_across"] = "auto"
    milk = item(dims=(48, 48, 120), position=(40, 50, 60), item_id="milk#1", sequence=1)
    coke = item(dims=(66, 66, 122), position=(40, 120, 61), item_id="coca_cola#1", sequence=2)
    assert g.gripper_hits_items(coke, [milk], cfg) == ["milk#1"]   # 콜라 손가락(바닥 위 102 mm)이 우유(120 mm)에 닿음
    short = item(dims=(48, 48, 40), position=(40, 50, 20), item_id="short#1", sequence=1)
    assert g.gripper_hits_items(coke, [short], cfg) == []          # 낮은 상품 위로는 손가락이 지나감


# ---------------------------------------------------------------- 옆 잡기 (원통 캔), 부드러운 봉투 벽

def side_cfg(cfg):
    cfg["grip"]["side_grip"]["styles"] = ["beverage_can", "can_rim"]
    return cfg


def test_side_grip_points_tool_horizontally_across_the_robot_direction(cfg):
    side_cfg(cfg)
    coke = item(dims=(66, 66, 122), position=(150, 150, 61), item_id="coca_cola#1")
    assert g.is_side_grip(coke, cfg)
    _, place = g.place_targets(coke, cfg)
    r = g.quat_to_matrix(place.quat_xyzw)
    center = g.item_center_base(coke, cfg)
    radial = np.append(center[:2] / np.linalg.norm(center[:2]), 0.0)
    assert r[2, 2] == pytest.approx(0.0, abs=1e-9)                 # 툴 z 수평
    assert abs(r[:, 2] @ radial) < 1e-9                             # 로봇-캔 방향에 수직 (접선 방향)
    opening = r @ g.gripper_model(cfg).opening_axis()
    assert opening[2] == pytest.approx(0.0, abs=1e-9) and abs(opening @ r[:, 2]) < 1e-9  # 손가락은 수평, 접근에 수직
    # 손가락 끝: 캔 높이 가운데 + 내려놓기 여유, 중심축을 depth_mm 지남
    assert place.position[2] * 1000 == pytest.approx(20 + 61 + 10)
    depth = (np.asarray(place.position[:2]) * 1000 - center[:2]) @ r[:2, 2]
    assert depth == pytest.approx(cfg["grip"]["side_grip"]["depth_mm"])
    assert g.grip_width(coke, cfg) == pytest.approx(66)


def test_side_direction_avoids_earlier_items(cfg):
    side_cfg(cfg)
    stack = item(dims=(85, 85, 95), position=(90, 60, 47.5), item_id="tall#1", sequence=1)
    coke = item(dims=(66, 66, 122), position=(90, 145, 61), item_id="coca_cola#1", sequence=2)
    g.choose_side_directions([stack, coke], cfg)
    assert g.gripper_hits_items(coke, [stack], cfg) == []           # 고른 방향은 앞 상품에 닿지 않음
    other = [c for c in g.side_candidates(g.item_center_base(coke, cfg)) if not np.allclose(c, coke._side_dir)][0]
    coke._side_dir = other
    assert g.gripper_hits_items(coke, [stack], cfg) == ["tall#1"]   # 반대 방향은 몸통이 앞 상품 위를 지남


def test_low_can_is_gripped_from_top(cfg):
    side_cfg(cfg)
    below = g.gripper_below_axis_mm(cfg)
    assert 35 < below < 45                                          # 눕힌 RG2 몸통 반폭 (약 39 mm)
    tuna = item(dims=(85, 85, 40), position=(150, 150, 20), item_id="tuna_can#1")
    assert not g.is_side_grip(tuna, cfg)                            # 40 mm 캔은 눕힌 그리퍼가 바닥에 닿음 → 위에서
    coke = item(dims=(66, 66, 122), position=(150, 150, 61), item_id="coca_cola#1")
    assert g.is_side_grip(coke, cfg) and g.side_grip_height(coke, cfg) == pytest.approx(61)
    short_can = item(dims=(66, 66, 70), position=(150, 150, 35), item_id="coca_cola#1")
    assert g.side_grip_height(short_can, cfg) == pytest.approx(below + 5)  # 가운데(35)보다 높여 바닥을 피함


def test_soft_walls_skip_the_gripper_wall_check(cfg, plan_dict):
    cfg["grip"]["grip_across"] = "narrower"
    step(plan_dict, "coca_cola#1")["position_mm"]["x"] = 50   # 단단한 벽이면 그리퍼가 벽에 닿는 위치
    assert any("hits the bag wall" in e for e in g.validate_plan(plan_dict, cfg))
    cfg["bag"]["soft_walls"] = True
    assert not any("hits the bag wall" in e for e in g.validate_plan(plan_dict, cfg))
