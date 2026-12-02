"""가짜 잡기 · 놓기 — 로봇 없이 흐름만 (기본)"""
import random
import threading

from runner import AFTER, BEFORE


class FakePicker:
    """sec 초 뒤 성공. fail_rate 확률로 실패 (fail_stage: before_grasp = 잡기 전, after_grasp = 잡은 뒤 → 멈춤)"""

    def __init__(self, sec=2.0, fail_rate=0.0, fail_stage=BEFORE, seed=None, log=None):
        self.sec, self.fail_rate, self.fail_stage = sec, fail_rate, fail_stage
        self.rng = random.Random(seed)
        self._cancel = threading.Event()

    def pick(self, item):
        self._cancel.clear()
        if self._cancel.wait(self.sec):
            return {"ok": False, "stage": "unknown", "grip_detected": False, "error": "취소됨"}
        if self.rng.random() < self.fail_rate:
            return {"ok": False, "stage": self.fail_stage, "grip_detected": self.fail_stage == AFTER,
                    "error": f"가짜 실패 ({self.fail_stage})"}
        return {"ok": True, "stage": AFTER, "grip_detected": True, "error": None, "fake": True}

    def cancel(self):
        self._cancel.set()


class FakePlacer:
    """바로 성공"""

    def start_order(self, order_id, items):
        pass

    def prepare(self, item):
        return True

    def place(self, item, pick_result):
        return {"ok": True}

    def finish_order(self, empty_hand):
        pass
