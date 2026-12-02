"""wonjun_exec — docker · /detect_obj/detections 를 흉내 낸 가짜로 (docker · ROS · 로봇 없음)"""
import json
import shlex
import threading
import time
import unittest
from types import SimpleNamespace

from helpers import RecordPlacer, make_runner

from backends.wonjun_exec import PATTERN, WonjunExecPicker
from runner import AFTER, BEFORE, UNKNOWN, Item

PICKED = {"state": "picked", "ready": False, "grip_detected": True, "robot_tcp_mm_zyz_deg": [400.0, -300.0, 270.0, -90.0, 90.0, 0.0],
          "gripper_width_mm": 62.5}
ERR_BEFORE = {"state": "error", "error": "Requested object was not segmented at this observation pose", "state_at_failure": "fine"}
ERR_AFTER = {"state": "error", "error": "RG2 lost the object during lift/extraction", "state_at_failure": "picking"}


class FakeProc:
    def __init__(self):
        self.code = None

    def poll(self):
        return self.code

    def terminate(self):
        self.code = -15

    def wait(self, timeout=None):
        return self.code

    def kill(self):
        self.code = -9


class FakeDocker:
    """popen 이 불리면 script 의 (지연초, 메시지 dict 또는 'exit:코드') 를 차례로 '토픽'에 보냄"""

    def __init__(self, script=()):
        self.script = list(script)
        self.callback = None
        self.runs, self.popens = [], []
        self.proc = None

    def listen(self, cb):
        self.callback = cb

    def run(self, cmd, **kw):
        self.runs.append(cmd)
        alive = self.proc is not None and self.proc.code is None
        if alive:
            self.proc.code = -15                           # pkill → 안쪽 프로세스 끝남
        return SimpleNamespace(returncode=0 if alive else 1)

    def popen(self, cmd, **kw):
        self.popens.append(cmd)
        self.proc = FakeProc()

        def play():
            for delay, what in self.script:
                time.sleep(delay)
                if isinstance(what, str) and what.startswith("exit:"):
                    self.proc.code = int(what[5:])
                else:
                    self.callback(json.dumps(what))
        threading.Thread(target=play, daemon=True).start()
        return self.proc


def item(keyword="coke", instruction="red Coca-Cola can"):
    return Item(1, 1, 1, keyword, "cola", "콜라", instruction)


class WonjunExecTest(unittest.TestCase):
    def make(self, script, timeout=3.0):
        d = FakeDocker(script)
        p = WonjunExecPicker(d.listen, domain_id=42, timeout=timeout, run=d.run, popen=d.popen, poll=0.02)
        return d, p

    def test_picked(self):
        d, p = self.make([(0.05, {"state": "moving_home"}), (0.05, {"state": "grasp_ready", "ready": True}), (0.05, PICKED)])
        r = p.pick(item())
        self.assertTrue(r["ok"])
        self.assertEqual((r["stage"], r["grip_detected"]), (AFTER, True))
        self.assertEqual(r["robot_tcp_mm_zyz_deg"], PICKED["robot_tcp_mm_zyz_deg"])
        self.assertEqual(r["gripper_width_mm"], 62.5)
        # ① 시작 전 정리 → ③ 실행 → ⑤ 결과 받고 끔
        self.assertEqual(len(d.runs), 2)
        self.assertTrue(all(c[-3:] == ["pkill", "-f", PATTERN] and c[:3] == ["docker", "exec", "vision"] for c in d.runs))
        self.assertEqual(d.proc.code, -15)

    def test_command(self):
        d, p = self.make([(0.02, PICKED)])
        p.pick(item(instruction="Narangd cider's can"))
        cmd = d.popens[0]
        self.assertEqual(cmd[:4], ["docker", "exec", "-e", "ROS_DOMAIN_ID=42"])
        self.assertEqual(cmd[-4:-1], ["vision", "bash", "-c"])
        script = cmd[-1]
        self.assertIn("source /opt/ros/jazzy/setup.bash && source /opt/dsr_ws/install/setup.bash && "
                      "source /ros2_ws/install/setup.bash", script)
        args = shlex.split(script.split("exec ", 1)[1])
        self.assertEqual(args, ["ros2", "run", "vision_project", "pick", "--normal", "--instruction",
                                "Narangd cider's can", "--headless"])

    def test_error_before_grasp(self):
        _, p = self.make([(0.05, ERR_BEFORE)])
        r = p.pick(item())
        self.assertEqual((r["ok"], r["stage"], r["grip_detected"]), (False, BEFORE, False))
        self.assertIn("not segmented", r["error"])

    def test_error_after_grasp(self):
        _, p = self.make([(0.05, ERR_AFTER)])
        r = p.pick(item())
        self.assertEqual((r["ok"], r["stage"]), (False, AFTER))

    def test_no_reply(self):
        _, p = self.make([], timeout=0.3)
        r = p.pick(item())
        self.assertEqual((r["ok"], r["stage"]), (False, UNKNOWN))
        self.assertIn("결과 없음", r["error"])

    def test_process_exits_without_result(self):
        _, p = self.make([(0.05, "exit:1")])
        r = p.pick(item())
        self.assertEqual((r["ok"], r["stage"]), (False, UNKNOWN))
        self.assertIn("결과 없이 끝남", r["error"])

    def test_old_message_before_start_ignored(self):
        d, p = self.make([(0.3, PICKED)])
        d.callback(json.dumps(ERR_AFTER))                     # 지난 실행의 메시지 (기다리기 전)
        r = p.pick(item())
        self.assertTrue(r["ok"])

    def test_runner_skips_before_grasp_errors_and_stops_after(self):
        # 잡기 전 실패 2번 → 건너뜀 (pick 2번 실행), 다음 물건은 잡은 뒤 실패 → 멈춤
        d, p = self.make([])
        scripts = [[(0.02, ERR_BEFORE)], [(0.02, ERR_BEFORE)], [(0.02, ERR_AFTER)]]
        orig = d.popen

        def popen(cmd, **kw):
            d.script = scripts.pop(0)
            return orig(cmd, **kw)
        p.popen = popen
        placer = RecordPlacer()
        r = make_runner(p, placer)
        ok, msg = r.submit(1, ["coke", "bag_snack", "coke"])
        m = json.loads(msg)
        self.assertFalse(ok)
        self.assertEqual(len(d.popens), 3)
        reasons = [s["reason"] for s in m["skipped"]]
        self.assertTrue(reasons[0].startswith("잡기 실패 2번"), reasons)
        self.assertTrue(reasons[1].startswith("잡은 뒤 실패"), reasons)
        self.assertEqual(reasons[2], "앞에서 멈춰 시도 안 함")
        self.assertTrue(m["holding"])
        self.assertNotIn(("place", "bag_snack"), placer.calls)

    def test_runner_timeout_cancels(self):
        _, p = self.make([], timeout=30.0)
        r = make_runner(p, RecordPlacer(), pick_timeout=0.3)
        t0 = time.monotonic()
        ok, msg = r.submit(1, ["coke"])
        self.assertFalse(ok)
        self.assertIn("시간 초과", json.loads(msg)["reason"])
        self.assertLess(time.monotonic() - t0, 3.0)


if __name__ == "__main__":
    unittest.main()
