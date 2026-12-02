"""sejin placer — 세진 클래스(DoosanArm · PickPlace)를 가짜로 바꿔 호출 순서 · home 미호출 · held 값 확인 (로봇 없음)
+ --real 확인 규칙"""
import ast
import contextlib
import io
import json
import unittest
from pathlib import Path
from types import SimpleNamespace

from helpers import OK, HERE, ScriptPicker, make_runner

from backends.sejin import SejinPlacer
from pick_pack_server import check_real, parse_args

JREADY = [0, 0, 90, 0, 90, 90]


class PlaceFailed(Exception):
    def __init__(self, msg, at_ready=True):
        super().__init__(msg)
        self.at_ready = at_ready


class FakeArm:
    def __init__(self, calls):
        self.calls = calls

    def home(self):
        self.calls.append(("home",))

    def movej(self, q, slow=False):
        self.calls.append(("movej", list(q)))


class FakePP:
    def __init__(self, calls, no_room=(), fail_place=()):
        self.calls, self.no_room, self.fail_place = calls, set(no_room), set(fail_place)
        self.reserved_spot = self.box_spot = None
        self.held_front, self.held_dir, self.held_grasp_h = False, None, None
        self.seen_held = []

    def new_bag(self):
        self.calls.append(("new_bag",))

    def use_box_guard(self):
        self.calls.append(("use_box_guard",))

    def ensure_bag(self):
        self.calls.append(("ensure_bag",))

    def prepare_basket(self, pid):
        self.calls.append(("prepare_basket", pid))
        if pid in self.no_room:
            return None
        self.reserved_spot = "spot"
        return "spot"

    def item(self, pid):
        return SimpleNamespace(height=122.0)

    def place_in_basket(self, pid):
        self.calls.append(("place_in_basket", pid))
        self.seen_held.append((self.held_front, self.held_dir, self.held_grasp_h))
        if pid in self.fail_place:
            raise PlaceFailed("놓기 실패 — 그리퍼 열지 않음", at_ready=True)
        self.reserved_spot = None

    # 절대 부르면 안 되는 것
    def run_order(self, *a):
        self.calls.append(("run_order",))

    def run_sequence(self, *a):
        self.calls.append(("run_sequence",))


def make_placer(calls, shelf_z=200.0, **kw):
    pp = FakePP(calls, **kw)
    arm = FakeArm(calls)
    mods = {"config": SimpleNamespace(JREADY=JREADY), "PlaceFailed": PlaceFailed}
    return SejinPlacer("/nonexistent", shelf_z=shelf_z, factory=lambda: (arm, pp, mods)), pp


WONJUN_OK = dict(OK, robot_tcp_mm_zyz_deg=[400.0, -300.0, 270.0, -90.0, 90.0, 0.0], gripper_width_mm=60.0)


class SejinPlacerTest(unittest.TestCase):
    def test_call_order_and_no_home(self):
        calls = []
        placer, pp = make_placer(calls)
        r = make_runner(ScriptPicker([WONJUN_OK, WONJUN_OK, WONJUN_OK]), placer)
        ok, msg = r.submit(1, ["coke", "coke", "bag_snack"])
        self.assertTrue(ok, msg)
        self.assertEqual(calls, [("new_bag",), ("use_box_guard",), ("ensure_bag",),
                                 ("prepare_basket", "cola"), ("place_in_basket", "cola"),
                                 ("prepare_basket", "cola"), ("place_in_basket", "cola"),
                                 ("prepare_basket", "snack_bag"), ("place_in_basket", "snack_bag"),
                                 ("movej", JREADY)])
        self.assertNotIn(("home",), calls)
        # 원준 TCP: zyz(-90, 90) → 툴 z 축 (0, -1, 0) 수평, z 270 - 들기 10 - 선반 200 = 60mm
        self.assertEqual(pp.seen_held[0], (True, (0.0, -1.0, 0.0), 60.0))

    def test_no_room_skips_before_pick(self):
        calls = []
        placer, _ = make_placer(calls, no_room={"snack_bag"})
        picker = ScriptPicker()
        r = make_runner(picker, placer)
        ok, msg = r.submit(1, ["bag_snack", "coke"])
        self.assertFalse(ok)
        self.assertEqual(picker.calls, ["coke"])
        self.assertEqual(json.loads(msg)["skipped"][0]["reason"], "봉투 자리 없음")
        self.assertEqual(calls[-1], ("movej", JREADY))           # 결국 빈손 → 대기 자세

    def test_place_failed_stops_without_home(self):
        calls = []
        placer, _ = make_placer(calls, fail_place={"cola"})
        r = make_runner(ScriptPicker([WONJUN_OK]), placer)
        ok, msg = r.submit(1, ["coke", "bag_snack"])
        m = json.loads(msg)
        self.assertFalse(ok)
        self.assertTrue(m["holding"])
        self.assertIn("놓기 실패", m["reason"])
        self.assertNotIn(("prepare_basket", "snack_bag"), calls)
        self.assertFalse(any(c[0] in ("home", "movej") for c in calls))   # 들고 있으면 대기 자세로도 안 감

    def test_held_defaults_when_unknown(self):
        placer, pp = make_placer([], shelf_z=None)
        placer._ready()
        it = SimpleNamespace(pid="snack_bag", name="과자")
        h = placer.held_values(it, {"ok": True})                 # TCP 없음
        self.assertEqual((h["held_dir"], h["held_grasp_h"]), (None, None))
        self.assertTrue(h["warnings"])
        h = placer.held_values(it, WONJUN_OK)                    # 선반 높이 모름 (fixed_shelf.json 에 없음)
        self.assertEqual(h["held_dir"], (0.0, -1.0, 0.0))
        self.assertIsNone(h["held_grasp_h"])
        tilted = dict(WONJUN_OK, robot_tcp_mm_zyz_deg=[400, -300, 270, 0, 180, 0])   # 위에서 아래로 (수평 아님)
        self.assertIsNone(placer.held_values(it, tilted)["held_dir"])

    def test_source_never_calls_home_or_own_loops(self):
        tree = ast.parse((HERE / "backends" / "sejin.py").read_text(encoding="utf-8"))
        bad = {"home", "run_order", "run_sequence", "run_nearest", "RealBackend"}
        used = {n.func.attr if isinstance(n.func, ast.Attribute) else getattr(n.func, "id", None)
                for n in ast.walk(tree) if isinstance(n, ast.Call)}
        self.assertEqual(used & bad, set())


class RealGuardTest(unittest.TestCase):
    def setUp(self):
        quiet = contextlib.redirect_stdout(io.StringIO())
        quiet.__enter__()
        self.addCleanup(quiet.__exit__, None, None, None)

    def ask(self, answer):
        asked = []
        return asked, (lambda prompt: asked.append(prompt) or answer)

    def test_fake_needs_nothing(self):
        asked, ask = self.ask("no")
        self.assertTrue(check_real(parse_args([]), ask))
        self.assertTrue(check_real(parse_args(["--placer", "manual"]), ask))
        self.assertEqual(asked, [])

    def test_real_parts_need_flag_and_yes(self):
        for argv in (["--picker", "wonjun_exec"], ["--placer", "sejin"], ["--picker", "wonjun_exec", "--placer", "sejin"]):
            asked, ask = self.ask("yes")
            self.assertFalse(check_real(parse_args(argv), ask), argv)     # --real 없음
            self.assertEqual(asked, [])
            self.assertFalse(check_real(parse_args(argv + ["--real"]), self.ask("no")[1]))
            self.assertTrue(check_real(parse_args(argv + ["--real"]), self.ask("yes")[1]))

    def test_defaults(self):
        a = parse_args(["--picker", "wonjun_exec", "--placer", "manual", "--handover-timeout", "200"])
        self.assertEqual(a.pick_timeout, 300.0)
        self.assertGreater(a.place_timeout, 200.0)


if __name__ == "__main__":
    unittest.main()
