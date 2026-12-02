"""runner 반복 · 안전 규칙 (로봇 · ROS 없음)

  cd integration/pick_pack_server && python3 -m unittest discover -s tests -v
"""
import json
import threading
import time
import unittest

from helpers import FAIL_AFTER, FAIL_BEFORE, OK, RecordPlacer, ScriptPicker, make_runner

ORDER = ["coke", "coke", "bag_snack"]       # 콜라 2 + 쫄병(과자) 1


def wait_until(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class RunnerTest(unittest.TestCase):
    def submit(self, runner, keywords=ORDER, oid=7):
        ok, msg = runner.submit(oid, keywords)
        return ok, (json.loads(msg) if msg.startswith("{") else msg)

    def test_three_items_ok(self):
        picker, placer = ScriptPicker(), RecordPlacer()
        r = make_runner(picker, placer)
        ok, m = self.submit(r)
        self.assertTrue(ok)
        self.assertEqual(m["picked"], {"cola": 2, "snack_bag": 1})
        self.assertEqual(m["skipped"], [])
        self.assertFalse(m["holding"])
        self.assertEqual(placer.calls, [("start", 7), ("prepare", "coke"), ("place", "coke"), ("prepare", "coke"),
                                        ("place", "coke"), ("prepare", "bag_snack"), ("place", "bag_snack"),
                                        ("finish", True)])
        dones = [p["done"] for p in r.progress]
        self.assertEqual(max(dones), 3)
        self.assertIn(1, dones)
        self.assertIn(2, dones)
        self.assertTrue(all(p["total"] == 3 and p["order_id"] == 7 for p in r.progress))
        self.assertEqual({p["current"] for p in r.progress}, {"cola", "snack_bag"})   # 웹 상품 id (키워드 아님)
        self.assertEqual(r.status()["state"], "idle")

    def test_retry_then_ok(self):
        picker = ScriptPicker([FAIL_BEFORE])
        r = make_runner(picker)
        ok, m = self.submit(r, ["coke"])
        self.assertTrue(ok)
        self.assertEqual(picker.calls, ["coke", "coke"])

    def test_before_grasp_fail_twice_skips_and_continues(self):
        picker, placer = ScriptPicker([FAIL_BEFORE, FAIL_BEFORE]), RecordPlacer()
        r = make_runner(picker, placer)
        ok, m = self.submit(r)
        self.assertFalse(ok)
        self.assertEqual(m["picked"], {"cola": 1, "snack_bag": 1})
        self.assertEqual([s["keyword"] for s in m["skipped"]], ["coke"])
        self.assertIn("잡기 실패 2번", m["skipped"][0]["reason"])
        self.assertFalse(m["holding"])
        self.assertIn(("unprepare", "coke"), placer.calls)
        self.assertEqual(r.status()["state"], "idle")

    def _assert_stopped(self, r, ok, m, placer, picked=None):
        self.assertFalse(ok)
        self.assertTrue(m["holding"])
        self.assertEqual(m["picked"], picked or {})
        self.assertEqual(len(m["skipped"]), 3 - sum((picked or {}).values()))
        self.assertTrue(all(s["reason"] == "앞에서 멈춰 시도 안 함" for s in m["skipped"][1:]))
        self.assertIn(("finish", False), placer.calls)          # 들고 있을 수 있으면 빈손 아님
        st = r.status()
        self.assertEqual((st["state"], st["holding"]), ("stopped", True))

    def test_after_grasp_fail_stops(self):
        picker, placer = ScriptPicker([FAIL_AFTER]), RecordPlacer()
        r = make_runner(picker, placer)
        ok, m = self.submit(r)
        self._assert_stopped(r, ok, m, placer)
        self.assertEqual(picker.calls, ["coke"])                  # 다시 시도하지 않음

    def test_grip_detected_failure_stops(self):
        picker, placer = ScriptPicker([dict(FAIL_BEFORE, grip_detected=True)]), RecordPlacer()
        r = make_runner(picker, placer)
        ok, m = self.submit(r)
        self._assert_stopped(r, ok, m, placer)
        self.assertIn("그리퍼가 물건을 쥠", m["reason"])

    def test_unknown_stage_stops(self):
        picker, placer = ScriptPicker([{"ok": False, "stage": "unknown", "error": "?"}]), RecordPlacer()
        r = make_runner(picker, placer)
        ok, m = self.submit(r)
        self._assert_stopped(r, ok, m, placer)

    def test_pick_timeout_stops_and_cancels(self):
        picker, placer = ScriptPicker(["sleep"]), RecordPlacer()
        r = make_runner(picker, placer, pick_timeout=0.3)
        ok, m = self.submit(r)
        self._assert_stopped(r, ok, m, placer)
        self.assertIn("시간 초과", m["reason"])
        self.assertEqual(picker.cancelled, 1)

    def test_pick_exception_stops(self):
        picker, placer = ScriptPicker([RuntimeError("docker 없음")]), RecordPlacer()
        r = make_runner(picker, placer)
        ok, m = self.submit(r)
        self._assert_stopped(r, ok, m, placer)
        self.assertIn("결과 없음", m["reason"])

    def test_place_fail_stops(self):
        placer = RecordPlacer(place_fail={2})
        r = make_runner(ScriptPicker(), placer)
        ok, m = self.submit(r)
        self._assert_stopped(r, ok, m, placer, picked={"cola": 1})
        self.assertIn("놓기 실패", m["reason"])

    def test_place_timeout_stops(self):
        placer = RecordPlacer(place_sec=1.0)
        r = make_runner(ScriptPicker(), placer, place_timeout=0.2)
        ok, m = self.submit(r)
        self._assert_stopped(r, ok, m, placer)

    def test_no_room_skips_without_picking(self):
        picker, placer = ScriptPicker(), RecordPlacer(no_room={"bag_snack"})
        r = make_runner(picker, placer)
        ok, m = self.submit(r)
        self.assertFalse(ok)
        self.assertEqual(m["picked"], {"cola": 2})
        self.assertEqual(m["skipped"], [{"pid": "snack_bag", "keyword": "bag_snack", "reason": "봉투 자리 없음"}])
        self.assertEqual(picker.calls, ["coke", "coke"])
        self.assertFalse(m["holding"])

    def test_unknown_keyword_skips(self):
        r = make_runner()
        ok, m = self.submit(r, ["coke", "banana"])
        self.assertFalse(ok)
        self.assertEqual(m["skipped"][0]["keyword"], "banana")

    def test_busy_while_running(self):
        r = make_runner(ScriptPicker(sec=0.3))
        t = threading.Thread(target=self.submit, args=(r,))
        t.start()
        self.assertTrue(wait_until(lambda: r.status()["state"] == "picking"))
        self.assertEqual(r.submit(8, ["coke"]), (False, "busy"))
        t.join()
        self.assertTrue(r.submit(9, ["coke"])[0])                # 끝나면 다시 받음

    def test_holding_refuses_until_handed_over(self):
        r = make_runner(ScriptPicker([FAIL_AFTER]))
        self.submit(r)
        ok, m = self.submit(r, ["coke"], oid=8)
        self.assertFalse(ok)
        self.assertTrue(m["reason"].startswith("holding"))
        self.assertEqual(r.handed_over()[0], True)               # 사람이 빈손 확인
        self.assertEqual(r.status()["state"], "idle")
        self.assertTrue(self.submit(r, ["coke"], oid=9)[0])

    def test_pause_waits_after_place_then_resume(self):
        picker, placer = ScriptPicker(sec=0.2), RecordPlacer()
        r = make_runner(picker, placer)
        out = {}
        t = threading.Thread(target=lambda: out.setdefault("r", self.submit(r)))
        t.start()
        self.assertTrue(wait_until(lambda: picker.calls))       # 첫 물건 잡는 중
        r.pause()
        self.assertTrue(wait_until(lambda: r.status()["state"] == "paused"))
        time.sleep(0.5)
        self.assertEqual(picker.calls, ["coke"])                  # 첫 물건은 놓고, 다음 물건 전에 멈춤
        self.assertEqual(placer.calls[-1], ("place", "coke"))
        st = r.status()
        self.assertEqual((st["paused"], st["done"], st["holding"]), (True, 1, False))
        self.assertTrue(any(p["paused"] and "일시 정지" in p["message"] for p in r.progress))
        r.resume()
        t.join(5)
        self.assertTrue(out["r"][0])
        self.assertEqual(len(picker.calls), 3)

    def test_pause_before_order_waits_before_first_item(self):
        picker = ScriptPicker()
        r = make_runner(picker)
        r.pause()
        out = {}
        t = threading.Thread(target=lambda: out.setdefault("r", self.submit(r, ["coke"])))
        t.start()
        self.assertTrue(wait_until(lambda: r.status()["state"] == "paused"))
        time.sleep(0.3)
        self.assertEqual(picker.calls, [])
        r.resume()
        t.join(5)
        self.assertTrue(out["r"][0])


class ManualPlacerTest(unittest.TestCase):
    def make(self, timeout):
        from backends.manual import ManualPlacer
        prompts = []
        return ManualPlacer(timeout=timeout, stdin=False, prompt=prompts.append), prompts

    def test_handed_over_service(self):
        placer, prompts = self.make(5.0)
        r = make_runner(ScriptPicker(), placer)
        done = {}
        t = threading.Thread(target=lambda: done.setdefault("r", r.submit(3, ["coke", "bag_snack"])))
        t.start()
        for n in (1, 2):
            self.assertTrue(wait_until(lambda: len(prompts) == n))
            self.assertIn(f"{n}/2", prompts[-1])
            self.assertTrue(wait_until(lambda: r.handed_over()[0]))
        t.join(5)
        self.assertTrue(done["r"][0])
        self.assertIn("콜라, 1/2", prompts[0])
        self.assertEqual(r.handed_over(), (False, "기다리는 물건이 없음"))

    def test_enter_key(self):
        import io
        import os
        from backends.manual import ManualPlacer
        rfd, wfd = os.pipe()
        prompts = []
        stdin = io.TextIOWrapper(io.FileIO(rfd))
        placer = ManualPlacer(timeout=5.0, stdin=stdin, prompt=prompts.append)
        r = make_runner(ScriptPicker(), placer)
        done = {}
        t = threading.Thread(target=lambda: done.setdefault("r", r.submit(4, ["coke"])))
        t.start()
        self.assertTrue(wait_until(lambda: prompts))
        os.write(wfd, b"\n")
        t.join(5)
        os.close(wfd)                                            # 입력 끝 → 읽는 스레드가 끝남
        self.assertTrue(wait_until(lambda: not placer._reader.is_alive()))
        stdin.close()
        self.assertTrue(done["r"][0])

    def test_timeout_stops_holding(self):
        placer, _ = self.make(0.3)
        r = make_runner(ScriptPicker(), placer)
        ok, msg = r.submit(5, ["coke", "coke"])
        m = json.loads(msg)
        self.assertFalse(ok)
        self.assertTrue(m["holding"])
        self.assertIn("받지 않음", m["reason"])
        self.assertEqual(r.status()["state"], "stopped")


if __name__ == "__main__":
    unittest.main()
