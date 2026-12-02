"""사람이 받기 — 로봇이 든 물건을 사람이 받아 그리퍼를 열고 알려 줌 (세진 놓기 없이 원준 잡기만 시험할 때)

  알리는 방법 (먼저 온 것): 이 터미널에서 Enter / ros2 service call /pick_pack/handed_over std_srvs/srv/Trigger
  timeout 초 안에 안 오면 실패 → runner 가 "들고 있음" 으로 멈춤
"""
import sys
import threading


class ManualPlacer:
    def __init__(self, timeout=120.0, log=None, stdin=None, prompt=lambda s: print(s, flush=True)):
        self.timeout, self.log, self.prompt = timeout, log, prompt
        self._event = threading.Event()
        self._waiting = False
        self._lock = threading.Lock()
        stdin = sys.stdin if stdin is None else stdin
        if stdin is not False and stdin is not None:
            self._reader = threading.Thread(target=self._read, args=(stdin,), daemon=True, name="manual-enter")
            self._reader.start()

    def _read(self, stdin):
        while True:
            try:
                line = stdin.readline()
            except (OSError, ValueError):
                return
            if not line:                      # 입력 없음 (터미널이 아님) → 서비스로만 받음
                return
            self.handed_over(source="Enter")

    def handed_over(self, source="service"):
        with self._lock:
            if not self._waiting:
                return False
            self._event.set()
        if self.log:
            self.log.info(f"🙋 받음 ({source})")
        return True

    def start_order(self, order_id, items):
        pass

    def prepare(self, item):
        return True

    def place(self, item, pick_result):
        with self._lock:
            self._event.clear()
            self._waiting = True
        self.prompt(f"\n👉 물건을 받고 그리퍼를 연 뒤 Enter ({item.label}) — 또는 /pick_pack/handed_over "
                    f"({self.timeout:g}초 안에)")
        try:
            got = self._event.wait(self.timeout)
        finally:
            with self._lock:
                self._waiting = False
        if not got:
            return {"ok": False, "error": f"사람이 {self.timeout:g}초 안에 받지 않음"}
        return {"ok": True}

    def cancel(self):
        with self._lock:
            self._waiting = False

    def finish_order(self, empty_hand):
        pass
