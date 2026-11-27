"""item_shapes.py, item_meshes.py, mesh_io.py 시험 (ROS 없이)."""

from pathlib import Path

import numpy as np
import pytest
import yaml

from packing_motion import geometry as g
from packing_motion import item_meshes
from packing_motion.item_shapes import appearance, collision_shape, product_id, visual_pose
from packing_motion.mesh_io import read_stl, write_stl

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def cfg():
    with open(ROOT / "config" / "packing.yaml") as f:
        return yaml.safe_load(f)


def item(item_id, dims, shape=None, **kw):
    return g.Item(sequence=1, item_id=item_id, layer=1, position_mm=kw.get("position", (150, 120, dims[2] / 2)),
                  orientation=kw.get("orientation", "upright"), yaw_deg=kw.get("yaw", 0), dims_mm=dims,
                  default_orientation=kw.get("default", "upright"), shape=shape)


@pytest.mark.parametrize("item_id, expected", [
    ("coca_cola#1", "coca_cola"), ("spam_1", "spam"), ("tuna_can#12", "tuna_can"), ("new_item", "new_item")])
def test_product_id(item_id, expected):
    assert product_id(item_id) == expected


@pytest.mark.parametrize("item_id, shape, style", [
    ("tuna_can#1", None, "can_rim"),
    ("spam_can#1", None, "rounded_can"),
    ("milk_pack#1", None, "gable_carton"),
    ("soap_box#1", None, "thin_box"),
    ("snack_bag#1", None, "pillow_bag"),
    ("mini_tissue#1", None, "tissue_pack"),
    ("egg_pack#1", None, "egg_carton"),
    ("mystery#1", "cylinder", "beverage_can"),   # 상품 표에 없으면 계획 shape
    ("mystery#1", "bag", "pillow_bag"),
    ("new_item#1", None, "box"),                 # 모양 정보 없음
])
def test_appearance_lookup(cfg, item_id, shape, style):
    assert appearance(item(item_id, (50, 50, 50), shape), cfg).style == style


def test_product_color_override(cfg):
    choco = appearance(item("chocolate#1", (145, 65, 12)), cfg)
    soap = appearance(item("soap#1", (90, 55, 30)), cfg)
    assert choco.style == soap.style == "thin_box" and choco.color != soap.color


def test_collision_shape_is_simple(cfg):
    kind, dims, _, _ = collision_shape(item("tuna_can#1", (85, 85, 40)), cfg)
    assert kind == "cylinder" and dims == pytest.approx([0.040, 0.0425])
    kind, dims, _, _ = collision_shape(item("jjolbyeong#1", (150, 115, 55), "bag", yaw=90), cfg)
    assert kind == "box" and dims == pytest.approx([0.115, 0.150, 0.055])   # 외접 상자, yaw 반영


def test_squeezed_bag_collision_box_fits_between_open_fingers(cfg):
    bag = item("jjolbyeong#1", (150, 115, 55), "bag", yaw=90)
    bag.deformable = True
    _, dims, _, _ = collision_shape(bag, cfg)
    release = g.release_width(bag, cfg)
    clearance = cfg["gripper_model"]["deformable_collision_clearance_mm"]
    assert dims == pytest.approx([(release - clearance) / 1000.0, 0.150, 0.055])  # 손가락은 봉투 x로 벌어짐 (115 쪽)


def test_visual_pose_scales_mesh_and_lays_flat(cfg):
    position, quat, scale = visual_pose(item("spam#1", (100, 60, 55)), cfg)
    assert scale == pytest.approx((1.0, 1.0, 1.0))
    _, _, scale = visual_pose(item("spam#1", (110, 60, 66)), cfg)
    assert scale == pytest.approx((1.1, 1.0, 1.2))
    _, quat, _ = visual_pose(item("soap#1", (90, 55, 30), orientation="flat"), cfg)
    assert g.quat_to_matrix(quat)[:, 2] == pytest.approx([0, -1, 0], abs=1e-9)  # 상품 z(높이)가 봉투 -y로 누움


def test_every_style_builds_a_closed_outward_mesh(cfg):
    for name, style in cfg["items"]["styles"].items():
        vertices, faces = item_meshes.build(name, style)
        size = (vertices.max(0) - vertices.min(0)) * 1000
        assert size == pytest.approx(style["nominal_mm"], abs=0.6), name
        tri = vertices[faces]
        volume = np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6
        assert volume > 0, name                        # 법선이 바깥쪽


def test_stl_round_trip(tmp_path):
    vertices, faces = item_meshes.box(0.1, 0.06, 0.03)
    write_stl(tmp_path / "box.stl", vertices, faces)
    v, f = read_stl(tmp_path / "box.stl")
    assert len(f) == 12 and (v.max(0) - v.min(0)) == pytest.approx([0.1, 0.06, 0.03])


def test_committed_meshes_are_up_to_date(cfg, tmp_path):
    """meshes/items/*.stl이 현재 config로 다시 만든 것과 같은지 (다르면 make_item_meshes를 다시 실행)."""
    item_meshes.write_all(cfg, tmp_path)
    for name in cfg["items"]["styles"]:
        assert (tmp_path / f"{name}.stl").read_bytes() == (ROOT / "meshes" / "items" / f"{name}.stl").read_bytes(), name
