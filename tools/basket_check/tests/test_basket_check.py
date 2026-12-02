"""봉투 인식 도구 — 안전 규칙 · 파일 형식 (로봇 · 카메라 · 모델 없이)

  cd tools/basket_check && python3 -m unittest discover -s tests -v
(ROS 를 source 하지 않으면 rclpy 가 필요한 테스트 하나는 건너뜀)
"""
import ast
import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))

import common  # noqa: E402
import capture_basket as CB  # noqa: E402

VIEW = [80.6, 19.6, 66.5, 0.0, 93.9, 80.6]


def quiet():
    return contextlib.redirect_stdout(io.StringIO())


class DomainRuleTest(unittest.TestCase):
    def test_only_73_allowed_for_virtual_tests(self):
        for d in ("70", "42", "0"):
            with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": d}), self.assertRaises(SystemExit) as e:
                common.require_test_domain("--fake-camera")
            self.assertIn("ROS_DOMAIN_ID=73", str(e.exception))
            self.assertIn("ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST", str(e.exception))
        with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "73"}):
            common.require_test_domain("--fake-camera")               # 통과

    def args(self, *argv):
        ns = mock.Mock(move=False, allow_example_pose=False, fake_camera=None)
        for a in argv:
            setattr(ns, a, True if a != "fake_camera" else "synth")
        return ns

    def test_capture_rules(self):
        taught = {"basket_view_taught": True}
        example = {"basket_view_taught": False}
        with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "70"}):
            CB.check_args(self.args(), example)                       # 70: 지금 자세 촬영만은 허용
            for a in (("move",), ("fake_camera",)):
                with quiet(), self.assertRaises(SystemExit):
                    CB.check_args(self.args(*a), taught)              # 70: --move · --fake-camera 거부
        with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "73"}):
            CB.check_args(self.args("move"), taught)                  # 티칭된 자세면 허용
            with quiet(), self.assertRaises(SystemExit):
                CB.check_args(self.args("move"), example)             # 예시값이면 거부
            with quiet():
                CB.check_args(self.args("move", "allow_example_pose"), example)   # 가상 시험용으로만 허용
            with self.assertRaises(SystemExit):
                CB.check_args(self.args("allow_example_pose"), taught)            # --move 없이 못 씀


class NoMotionTest(unittest.TestCase):
    def test_robotio_refuses_motion_unless_allowed(self):
        calls = []
        io_ = CB.RobotIO.__new__(CB.RobotIO)
        io_._dr = mock.Mock(movej=lambda *a, **k: calls.append("movej") or 0, mwait=lambda: None)
        io_.allow_motion = False
        with self.assertRaises(RuntimeError):
            io_.movej_slow(VIEW, 10, 10)
        self.assertEqual(calls, [])
        io_.allow_motion = True
        io_.movej_slow(VIEW, 10, 10)
        self.assertEqual(calls, ["movej"])

    def test_source_moves_only_in_move_branch(self):
        """capture_basket.py: 로봇 movej 는 movej_slow 한 곳, movej_slow 는 'if args.move:' 안 한 곳, 그리퍼 · home 없음"""
        src = (HERE / "capture_basket.py").read_text(encoding="utf-8")
        tree = ast.parse(src)
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]
        names = [c.func.attr for c in calls]
        self.assertEqual(names.count("movej"), 1)
        self.assertEqual(names.count("movej_slow"), 1)
        for bad in ("home", "grip", "release", "open_to", "movel", "movejx", "amovej"):
            self.assertNotIn(bad, names)
        move_ifs = [n for n in ast.walk(tree) if isinstance(n, ast.If) and ast.unparse(n.test) == "args.move"]
        inside = {id(c) for f in move_ifs for c in ast.walk(f) if isinstance(c, ast.Call)}
        slow = [c for c in calls if c.func.attr == "movej_slow"]
        self.assertTrue(slow and all(id(c) in inside for c in slow))
        self.assertIn("RobotIO(allow_motion=args.move)", src)

    def test_main_without_move_never_moves(self):
        try:
            import rclpy  # noqa: F401
        except ImportError:
            self.skipTest("rclpy 없음 (ROS source 필요)")
        import numpy as np
        made = []

        class FakeRobot:
            def __init__(self, allow_motion=False, wait=5.0):
                self.allow_motion, self.moves = allow_motion, []
                made.append(self)

            def read(self):
                return common.assumed_posx(VIEW), list(VIEW)

            def movej_slow(self, *a):
                self.moves.append(a)

        class FakeCam:
            def capture(self, rclpy):
                return np.zeros((48, 64, 3), np.uint8), np.full((48, 64), 450, np.uint16), \
                    {"fx": 50.0, "fy": 50.0, "ppx": 32.0, "ppy": 24.0}

            def destroy_node(self):
                pass

        import vision.camera
        with tempfile.TemporaryDirectory() as d, mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "70"}), \
                mock.patch.object(CB, "RobotIO", FakeRobot), mock.patch.object(vision.camera, "Camera", FakeCam), quiet():
            rc = CB.main(["--out", str(Path(d) / "c.npz")], answer=lambda p: "y")
            self.assertEqual(rc, 0)
            keys = set(np.load(Path(d) / "c.npz").files)
        self.assertEqual(len(made), 1)
        self.assertFalse(made[0].allow_motion)
        self.assertEqual(made[0].moves, [])
        self.assertEqual(keys, set(common.NPZ_KEYS))


class FilesTest(unittest.TestCase):
    def test_npz_roundtrip_keys(self):
        import numpy as np
        shot = (np.zeros((4, 5, 3), np.uint8), np.ones((4, 5), np.uint16), {"fx": 1.0, "fy": 2.0, "ppx": 3.0, "ppy": 4.0})
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "x.npz"
            common.save_capture(str(p), [shot, shot], tcp_posx=[1, 2, 3, 4, 5, 6], tcp_posj=VIEW, tcp_source="robot")
            self.assertEqual(set(np.load(p).files), set(common.NPZ_KEYS))
            c = common.load_capture(str(p))
            self.assertEqual(len(c["shots"]), 2)
            self.assertEqual(c["tcp_posx"], [1, 2, 3, 4, 5, 6])
            common.save_capture(str(p), [shot])
            self.assertIsNone(common.load_capture(str(p))["tcp_posx"])   # TCP 없음

    def test_positions_option_does_not_copy(self):
        config = common.sejin_config()
        sejin_file = Path(config.POSITIONS_FILE)
        existed = sejin_file.exists()
        saved = (list(config.BASKET_VIEW_POSE), list(config.BASKET_CENTER), list(config.UNTAUGHT_POSITIONS), set(config._TAUGHT))
        try:
            with tempfile.TemporaryDirectory() as d:
                p = Path(d) / "positions.json"
                p.write_text(json.dumps({"basket_view": [1, 2, 3, 4, 5, 6], "basket_center": [10, 20, 30, 0, 180, 0]}))
                pos = common.apply_positions(str(p))
            self.assertTrue(pos["basket_view_taught"])
            self.assertEqual(config.BASKET_VIEW_POSE, [1, 2, 3, 4, 5, 6])
            self.assertEqual(sejin_file.exists(), existed)               # 세진 폴더에 만들지 않음
        finally:
            config.BASKET_VIEW_POSE, config.BASKET_CENTER, config.UNTAUGHT_POSITIONS, config._TAUGHT = saved

    def test_tcp_check(self):
        tip = common.assumed_posx(VIEW)
        self.assertTrue(common.tcp_check(tip, VIEW)["ok"])
        flange = list(tip)
        from robot.sim_arm import fk, matrix_to_pose
        flange = matrix_to_pose(fk(VIEW, tcp=0.0))
        r = common.tcp_check(flange, VIEW)
        self.assertFalse(r["ok"])
        self.assertIn("플랜지", r["note"])

    def test_pose_report_example_view_looks_down(self):
        rep = common.pose_report(common.assumed_posx(VIEW))
        self.assertTrue(rep["looks_down"])
        self.assertLess(rep["dist_to_basket_center"], 60)


class OfflinePaintTest(unittest.TestCase):
    def test_placed_item_is_drawn_into_depth(self):
        import numpy as np
        import plan_basket_offline as PO
        import synth
        from logic.basket import Placed
        config = common.sejin_config()
        posx = common.assumed_posx(VIEW)
        color, depth, intr = synth.render(posx, synth.default_scene(empty=True), size=(320, 180),
                                          intr={"fx": 228.0, "fy": 228.0, "ppx": 160.0, "ppy": 90.0}, holes=False)
        cx, cy = config.BASKET_CENTER[:2]
        p = Placed("cola", cx + 15, cy - 10, 60.0, 60.0, 3.0, 123.0, 350.0, False)
        cam = PO.NpzCamera([(color, depth, intr)], posx, placed=[p])
        _, d2, _ = cam.capture()
        self.assertLess(int(d2.min()), int(depth[depth > 0].min()) - 100)   # 120mm 높아진 윗면이 보임
        cam_off = PO.NpzCamera([(color, depth, intr)], posx, placed=[p], paint=False)
        self.assertTrue(np.array_equal(cam_off.capture()[1], depth))


if __name__ == "__main__":
    unittest.main()
