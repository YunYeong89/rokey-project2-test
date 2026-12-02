"""테스트 공통 — 가짜 부품 (로봇 · ROS · docker 없음)"""
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from joblog import JobLog  # noqa: E402
from labels import Labels  # noqa: E402
from runner import AFTER, BEFORE, Runner  # noqa: E402

OK = {"ok": True, "stage": AFTER, "grip_detected": True, "error": None}
FAIL_BEFORE = {"ok": False, "stage": BEFORE, "grip_detected": False, "error": "못 찾음"}
FAIL_AFTER = {"ok": False, "stage": AFTER, "grip_detected": False, "error": "들다가 놓침"}


def quiet_log():
    d = tempfile.mkdtemp(prefix="pick_pack_test_")
    return JobLog(Path(d) / "log.jsonl", echo=None)


class ScriptPicker:
    """pick 마다 script 에서 하나씩 (dict 결과 / Exception 이면 raise). 다 쓰면 OK. sec 초 걸림"""

    def __init__(self, script=(), sec=0.0):
        self.script, self.sec = list(script), sec
        self.calls, self.cancelled = [], 0

    def pick(self, item):
        self.calls.append(item.keyword)
        time.sleep(self.sec)
        r = self.script.pop(0) if self.script else OK
        if isinstance(r, Exception):
            raise r
        if r == "sleep":
            time.sleep(10)
            return OK
        return dict(r)

    def cancel(self):
        self.cancelled += 1


class RecordPlacer:
    """호출 기록. no_room: 자리 없는 키워드, place_fail: 놓기 실패할 n번째(1부터) place"""

    def __init__(self, no_room=(), place_fail=(), place_sec=0.0):
        self.no_room, self.place_fail, self.place_sec = set(no_room), set(place_fail), place_sec
        self.calls = []
        self.places = 0
        self.lock = threading.Lock()

    def start_order(self, order_id, items):
        self.calls.append(("start", order_id))

    def prepare(self, item):
        self.calls.append(("prepare", item.keyword))
        return item.keyword not in self.no_room

    def unprepare(self, item):
        self.calls.append(("unprepare", item.keyword))

    def place(self, item, res):
        self.places += 1
        self.calls.append(("place", item.keyword))
        time.sleep(self.place_sec)
        if self.places in self.place_fail:
            return {"ok": False, "error": "놓기 동작 실패"}
        return {"ok": True}

    def finish_order(self, empty_hand):
        self.calls.append(("finish", empty_hand))


def make_runner(picker=None, placer=None, **kw):
    progress = []
    kw.setdefault("pick_timeout", 5.0)
    kw.setdefault("place_timeout", 5.0)
    kw.setdefault("prepare_timeout", 5.0)
    r = Runner(picker or ScriptPicker(), placer or RecordPlacer(), Labels(), quiet_log(),
               on_progress=progress.append, **kw)
    r.progress = progress
    return r
