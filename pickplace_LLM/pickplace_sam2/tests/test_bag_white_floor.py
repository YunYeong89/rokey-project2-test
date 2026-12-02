"""흰 비닐 = 바닥 (vision/bag.white_floor, config.BAG_WHITE_FLOOR) — 가상 사진으로 (로봇 · 카메라 · 모델 없이)
  cd pickplace_sam2 && python3 -m pytest tests/test_bag_white_floor.py -q"""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import config                                                      # noqa: E402
from vision import bag, geometry                                   # noqa: E402

W, H = 320, 240
INTR = {"fx": 307.5, "fy": 307.5, "ppx": W / 2, "ppy": H / 2}
FLOOR = 37.0
CAM_H = 560.0                                                      # 카메라가 바닥 위 이 높이에서 똑바로 내려다봄
WHITE, RED, BLUE = (235, 238, 240), (30, 30, 200), (200, 120, 40)  # BGR


def view_posx(cx=500.0, cy=0.0):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("x", 180, degrees=True).as_matrix()
    T[:3, 3] = [cx, cy, FLOOR + CAM_H]
    M = T @ np.linalg.inv(geometry._GRIPPER2CAM)
    return [float(v) for v in M[:3, 3]] + [float(v) for v in Rotation.from_matrix(M[:3, :3]).as_euler("ZYZ", degrees=True)]


def scene():
    """바닥(흰 비닐) 위에: 높은 흰 벽 띠(높이 180), 빨강 상자(높이 66), 가는 파랑 인쇄 띠(높이 10), 두꺼운 파랑 상자(높이 30)
    → (컬러, 깊이 mm, 봉투 마스크). 똑바로 내려다보므로 높이 h 인 윗면의 깊이 = CAM_H - h"""
    color = np.zeros((H, W, 3), np.uint8)
    color[:] = WHITE
    depth = np.full((H, W), CAM_H, np.float64)

    def put(y0, y1, x0, x1, bgr, h):
        color[y0:y1, x0:x1] = bgr
        depth[y0:y1, x0:x1] = CAM_H - h
    put(20, 220, 20, 34, WHITE, 180.0)                             # 흰 벽 (높음) → 남아야 함
    put(80, 150, 120, 180, RED, 66.0)                              # 빨강 콜라 → 남아야 함
    put(60, 63, 200, 290, BLUE, 10.0)                              # 가는 인쇄 띠 (3px ≈ 5mm) → 바닥
    put(170, 210, 220, 280, BLUE, 30.0)                            # 두꺼운 파랑 (40px ≈ 70mm) → 남아야 함
    depth[100:110, 60:70] = 0                                      # 흰 바닥의 깊이 구멍 → 바닥으로 채움
    mask = np.zeros((H, W), bool)
    mask[10:230, 10:310] = True
    color[:, 312:] = WHITE                                         # 마스크 밖 흰색 → 그대로
    depth[:, 312:] = CAM_H - 100.0
    return color, depth.astype(np.uint16), mask


def run(mask=True):
    color, depth, m = scene()
    out, st = bag.white_floor(color, depth, INTR, view_posx(), m if mask else None)
    return depth, out, st


_SAVED = {}


def setup_module():
    _SAVED["center"] = list(config.BASKET_CENTER)
    config.BASKET_CENTER = [500.0, 0.0, FLOOR] + list(config.BASKET_CENTER[3:])


def teardown_module():
    config.BASKET_CENTER = _SAVED["center"]


def test_default_is_off():
    assert config.BAG_WHITE_FLOOR is False or os.environ.get("PICKPLACE_BAG_WHITE_FLOOR") == "1"


def test_white_low_and_holes_become_floor():
    depth, out, st = run()
    assert abs(int(out[100, 60]) - CAM_H) <= 1                     # 구멍 → 바닥
    assert abs(int(out[105, 65]) - CAM_H) <= 1
    assert st["white_px"] > 0 and st["mask"] is True


def test_objects_and_high_white_are_kept():
    depth, out, st = run()
    assert out[100, 150] == depth[100, 150]                        # 빨강 콜라
    assert out[190, 250] == depth[190, 250]                        # 두꺼운 파랑
    assert out[100, 25] == depth[100, 25]                          # 높은 흰 벽 (BAG_WHITE_MAX_HEIGHT 이상)
    assert st["kept_high_px"] > 0
    assert out[100, 315] == depth[100, 315]                        # 마스크 밖


def test_thin_print_becomes_floor():
    depth, out, st = run()
    assert abs(int(out[61, 250]) - CAM_H) <= 1
    assert st["print_px"] > 0


def test_height_limit_is_config():
    old = config.BAG_WHITE_MAX_HEIGHT
    try:
        config.BAG_WHITE_MAX_HEIGHT = 1000.0                       # 높이 제한을 풀면 흰 벽도 바닥
        _, out, _ = run()
        assert abs(int(out[100, 25]) - CAM_H) <= 1
    finally:
        config.BAG_WHITE_MAX_HEIGHT = old


def test_scan_basket_calls_only_when_on(monkeypatch):
    """scan_basket: 꺼져 있으면 white_floor 를 부르지 않고 깊이도 그대로"""
    from logic import pick_place as PP
    calls = []
    monkeypatch.setattr(bag, "white_floor", lambda *a, **k: calls.append(1) or (a[1], {"white_px": 0, "print_px": 0, "kept_high_px": 0, "mask": False}))
    color, depth, _ = scene()
    posx = view_posx()
    pp = PP.PickPlace.__new__(PP.PickPlace)
    pp.arm = SimpleNamespace(movej=lambda *a, **k: None, current_posx=lambda: posx, rclpy=None)
    pp.camera = SimpleNamespace(capture=lambda rclpy: (color, depth, dict(INTR)))
    pp.placed, pp.bag_finder = [], None
    monkeypatch.setattr(PP.PickPlace, "ensure_bag", lambda self: None)
    monkeypatch.setattr(PP.time, "sleep", lambda s: None)
    for on, n in ((False, 0), (True, 1)):
        monkeypatch.setattr(config, "BAG_WHITE_FLOOR", on)
        pp.scan_basket()
        assert len(calls) == n
