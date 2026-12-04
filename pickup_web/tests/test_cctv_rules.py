"""픽업대 CCTV 장부 · 비교 규칙 테스트 (pickup/cctv.py, service, api/cctv.py) — 카메라 · mediapipe 없음, 가짜 이벤트 · 가짜 시계

실행: cd pickup_web && python3 -m pytest tests/test_cctv_rules.py -v
(임시 RUNTIME, 로봇 · ROS 없음, OpenAI 호출 없음)

시나리오: 정상 수령 / 도둑(10초 뒤 경보) / 10초 안에 QR → 정상 / 다시 놓음 → 취소 / 빈 칸에 물건 → 확인 필요 /
         허가 60초 지남 → 확인 필요 → 비면 경보 / 만료 바구니 치움 → 직원 정리 / 칸 대기열 /
         CCTV 끊김 · 오류에도 주문 · QR · 수령 정상 / 토큰 / 경보 영상 판정 · 24시간 삭제
"""
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import isolate_env  # noqa: E402,F401  (맨 먼저 — 임시 RUNTIME, 무게 순서 계획(OpenAI 안 부름))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from fastapi import HTTPException  # noqa: E402

from pickup.api import cctv as cctv_api  # noqa: E402
from pickup.api import pickup as pickup_api  # noqa: E402
from pickup.api.schemas import CctvVerdictReq, VerifyReq  # noqa: E402
from pickup.cctv import CctvHub  # noqa: E402
from pickup.config import CCTV_CLIP_DIR, QR_PREFIX, RUNTIME  # noqa: E402
from pickup.orders import Orders  # noqa: E402
from pickup.service import PickupService  # noqa: E402

WEB = Path(__file__).resolve().parent.parent
T0 = float(int(time.time()))          # 주문 만료 시각은 실제 시계로 정해지므로 지금 기준


class FakeRobot:
    mode = "mock"
    def send_order(self, *a, **k): pass
    def send_choice(self, *a, **k): pass
    def request_scan(self): pass
    def send_pickup(self, *a, **k): pass


def clean_runtime():
    isolate_env.check_runtime()
    shutil.rmtree(CCTV_CLIP_DIR, ignore_errors=True)
    for p in Path(RUNTIME).glob("*"):
        if p.is_file():
            p.unlink()


def tearDownModule():
    clean_runtime()          # cctv_clips 폴더를 남기지 않음 (다른 테스트 setUp 은 RUNTIME 파일만 unlink)


class HubBase(unittest.TestCase):
    """Orders + CctvHub 만 (서비스 없이). 시계는 self.now"""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="cctv_rules_"))
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.orders = Orders(self.tmp / "orders.json", expire_min=30)
        self.alerts = []
        self.hub = self.new_hub()
        self.orders.on_picked_up = lambda o: self.hub.on_picked_up(o, self.now)
        self.orders.on_expired = lambda o: self.hub.on_expired(o, self.now)
        self.now = T0
        self.cctv_q = self.hub.subscribe("cctv")       # CCTV 프로세스가 받을 SSE
        self.connect()

    def new_hub(self):
        return CctvHub(self.orders, token="tok", log_file=self.tmp / "cctv_log.json", clip_dir=self.tmp / "clips",
                       alert=lambda lv, text: self.alerts.append((lv, text)), now=T0)

    # ---------------------------------------------------------------- 도우미
    def at(self, sec):
        self.now = T0 + sec
        return self.now

    def connect(self):
        self.hub.event({"type": "heartbeat"}, self.now)

    def ready(self, code_items=None):
        o = self.orders.new(code_items or {"cola": 1})
        o = self.orders.mark_ready(o["order_id"], dict(o["items"]), {})
        return o, self.hub.assign(o, self.now)

    def ev(self, kind, slot=None, t=None):
        return self.hub.event({"type": kind, "slot": slot, "t": t}, self.now)

    def place(self, slot):
        self.assertEqual(self.ev("slot_filled", slot)["result"], "placed")

    def claim(self, o):
        self.assertIsNone(self.orders.claim(o, self.now))

    def tick(self, sec):
        self.at(sec)
        self.hub.event({"type": "heartbeat"}, self.now)     # CCTV 는 계속 살아 있음
        self.hub.tick(self.now)

    def pushed(self):
        out = []
        while not self.cctv_q.empty():
            out.append(self.cctv_q.get_nowait())
        return out

    def state(self, n):
        return self.hub.slot_state(self.hub.slots[n], self.now)

    def kinds(self):
        return [entry["kind"] for entry in self.hub.log]


class SlotAssignTest(HubBase):
    def test_slot1_first_then_2_then_queue(self):
        o1, s1 = self.ready()
        o2, s2 = self.ready()
        o3, s3 = self.ready()
        self.assertEqual((s1, s2, s3), (1, 2, None))
        self.assertEqual((o1["slot"], o2["slot"], o3.get("slot")), (1, 2, None))
        self.assertTrue(o3["slot_wait"])
        self.assertEqual(Orders.live_slot(o1), 1)
        self.assertIsNone(Orders.live_slot(o3))
        ready = [m for m in self.pushed() if m["type"] == "ready"]
        self.assertEqual([(m["order_id"], m["slot"]) for m in ready], [(o1["order_id"], 1), (o2["order_id"], 2)])
        # 1번 칸이 정상 수령으로 비면 기다리던 주문이 1번 칸으로
        self.place(1)
        self.claim(o1)
        self.ev("slot_empty", 1)
        self.assertEqual(o1["status"], "picked_up")
        self.assertTrue(o1["slot_released_at"])
        self.assertEqual(self.hub.slots[1]["order_id"], o3["order_id"])
        self.assertEqual((o3["slot"], o3["slot_wait"]), (1, False))
        self.assertEqual(self.hub.queue, [])

    def test_assign_is_idempotent(self):
        o, s = self.ready()
        self.assertEqual(self.hub.assign(o, self.now), s)
        self.assertEqual(sum(x["order_id"] == o["order_id"] for x in self.hub.slots.values()), 1)

    def test_rebuild_from_orders_after_restart(self):
        o1, _ = self.ready()
        o2, _ = self.ready()
        o3, _ = self.ready()                       # 대기열
        self.claim(o2)                             # 수령했지만 칸은 허가 중 → 다시 켜면 해제
        hub2 = self.new_hub()
        self.assertEqual(hub2.slots[1]["order_id"], o1["order_id"])
        self.assertIsNone(hub2.slots[2]["order_id"])
        self.assertTrue(o2["slot_released_at"])
        self.assertEqual(hub2.queue, [o3["order_id"]])


class ScenarioTest(HubBase):
    # ---------------------------------------------------------------- 1. 정상
    def test_normal_pickup(self):
        o, n = self.ready()
        self.assertEqual(self.state(n), "assigned")
        self.place(n)                                           # 사람이 상자를 놓음 → 수령 대기
        self.assertEqual(self.state(n), "waiting")
        self.at(30)
        self.claim(o)                                           # 키오스크 QR → 바로 수령 완료, 칸은 허가
        self.assertEqual(o["status"], "picked_up")
        self.assertEqual(self.state(n), "authorized")
        auth = [m for m in self.pushed() if m["type"] == "authorized"]
        self.assertEqual(auth[0]["slot"], n)
        self.assertEqual(auth[0]["valid_sec"], 60)
        self.at(40)
        self.assertEqual(self.ev("slot_empty", n)["result"], "picked")
        self.assertEqual(self.state(n), "free")
        self.assertIn("picked_up", [m["type"] for m in self.pushed()])
        for s in (45, 60, 120):
            self.tick(s)
        self.assertEqual(self.hub.alarms, {})
        self.assertIn("picked", self.kinds())

    # ---------------------------------------------------------------- 2. 도둑
    def test_thief_alarm_after_10s(self):
        o, n = self.ready()
        self.place(n)
        self.at(100)
        self.assertEqual(self.ev("slot_empty", n, t=self.now - 1.5)["result"], "suspect")   # 1.5초 안정화 전 순간
        self.assertEqual(self.state(n), "suspect")
        self.tick(100 - 1.5 + 9.9)
        self.assertEqual(self.hub.alarms, {})
        self.tick(100 - 1.5 + 10.0)
        self.assertEqual(len(self.hub.alarms), 1)
        a = next(iter(self.hub.alarms.values()))
        self.assertEqual((a["slot"], a["order_id"], a["status"]), (n, o["order_id"], "open"))
        self.assertEqual(a["empty_at"], T0 + 98.5)
        req = [m for m in self.pushed() if m["type"] == "alarm"]
        self.assertEqual(req[0]["alarm_id"], a["id"])
        self.assertEqual((req[0]["empty_at"], req[0]["pre_sec"], req[0]["post_sec"]), (T0 + 98.5, 7, 3))
        self.assertEqual(self.state(n), "free")                  # 칸은 해제 (다음 주문이 쓸 수 있게)
        self.assertEqual(o["status"], "ready_for_pickup")        # 주문은 그대로 — 판단은 관리자
        self.assertIsNone(Orders.live_slot(o))                    # 손님 화면에는 칸 번호를 더 안 보여 줌
        self.assertTrue(any(lv == "error" for lv, _ in self.alerts))
        self.tick(200)
        self.assertEqual(len(self.hub.alarms), 1)                 # 한 번만

    def test_qr_within_10s_is_normal(self):
        o, n = self.ready()
        self.place(n)
        self.at(50)
        self.ev("slot_empty", n)                                  # 먼저 집고 키오스크로
        self.tick(56)
        self.claim(o)                                             # 6초 뒤 QR
        self.assertEqual(o["status"], "picked_up")
        self.assertEqual(self.state(n), "free")
        self.assertIn("late_qr", self.kinds())
        self.tick(70)
        self.assertEqual(self.hub.alarms, {})

    def test_put_back_cancels_suspect(self):
        o, n = self.ready()
        self.place(n)
        self.at(10)
        self.ev("slot_empty", n)
        self.at(14)
        self.assertEqual(self.ev("slot_filled", n)["result"], "returned")
        self.assertEqual(self.state(n), "waiting")
        self.tick(30)
        self.assertEqual(self.hub.alarms, {})

    # ---------------------------------------------------------------- 3. 지나가는 사람 (칸 변화 없음)
    def test_passerby_no_alarm(self):
        o, n = self.ready()
        self.place(n)
        for s, kind in ((5, "person_in"), (9, "person_out"), (12, "person_in"), (15, "person_out")):
            self.at(s)
            self.ev(kind)
        self.tick(60)
        self.assertEqual(self.hub.alarms, {})
        self.assertEqual(self.state(n), "waiting")

    # ---------------------------------------------------------------- 그 밖의 비교 규칙
    def test_filled_empty_slot_is_check_only(self):
        self.assertEqual(self.ev("slot_filled", 2)["result"], "check")
        st = self.hub.status(self.now)["slots"][1]
        self.assertEqual(st["state"], "free")
        self.assertIn("물건", st["check"])
        self.assertEqual(self.hub.alarms, {})
        self.ev("slot_empty", 2)
        self.assertIsNone(self.hub.status(self.now)["slots"][1]["check"])
        self.tick(30)
        self.assertEqual(self.hub.alarms, {})

    def test_auth_timeout_then_check_then_alarm(self):
        o, n = self.ready()
        self.place(n)
        self.claim(o)
        self.tick(60.5)                                            # 허가 60초 지남, 칸은 그대로
        self.assertEqual(self.state(n), "waiting")
        self.assertIn("60초", self.hub.slots[n]["check"])
        self.assertEqual(self.hub.alarms, {})
        self.at(80)
        self.assertEqual(self.ev("slot_empty", n)["result"], "suspect")   # 허가 없이 비었음
        self.tick(90.1)
        self.assertEqual(len(self.hub.alarms), 1)

    def test_expired_basket_removed_is_staff_clear(self):
        o, n = self.ready()
        self.place(n)
        self.at(31 * 60)
        self.orders.sweep(self.now)                                # 만료
        self.assertEqual(o["status"], "expired")
        self.assertEqual(self.state(n), "expired")
        self.assertIn("expired", [m["type"] for m in self.pushed()])
        self.assertEqual(self.ev("slot_empty", n)["result"], "staff_clear")
        self.assertEqual(self.state(n), "free")
        self.tick(31 * 60 + 30)
        self.assertEqual(self.hub.alarms, {})
        self.assertIn("staff_clear", self.kinds())                 # 관리자 화면 기록에는 남김

    def test_mistake_rule_off_by_default_then_on(self):
        oa, na = self.ready()
        ob, nb = self.ready()
        self.place(na)
        self.place(nb)
        self.claim(oa)                                             # 1번 QR 인데 2번 칸이 빔
        self.assertEqual(self.ev("slot_empty", nb)["result"], "suspect")    # 착오 꺼짐 → 일반 의심
        self.assertEqual(self.hub.slots[nb]["suspect"]["deadline"] - self.now, 10)
        self.hub.slots[nb]["suspect"] = None
        self.hub.slots[nb]["filled"] = True
        self.hub.mistake_enabled = True
        self.assertEqual(self.ev("slot_empty", nb)["result"], "mistake")
        self.assertEqual(self.hub.slots[nb]["suspect"]["deadline"] - self.now, 30)

    def test_unplaced_slot_empty_is_ignored(self):
        o, n = self.ready()
        self.assertEqual(self.ev("slot_empty", n)["result"], "ignored")    # 아직 안 놓였음 (CCTV 시작 때 상태)
        self.tick(30)
        self.assertEqual(self.hub.alarms, {})

    def test_bad_events(self):
        with self.assertRaises(ValueError):
            self.ev("explode")
        with self.assertRaises(ValueError):
            self.ev("slot_empty", 9)


class ConnectionTest(HubBase):
    def test_offline_after_no_heartbeat_and_release_on_claim(self):
        o, n = self.ready()
        self.place(n)
        self.at(20)
        self.hub.tick(self.now)                                     # heartbeat 없음 (offline_sec 8)
        st = self.hub.status(self.now)
        self.assertFalse(st["connected"])
        self.assertEqual(st["disconnected_at"], T0 + 20)
        self.assertIn("offline", self.kinds())
        self.assertTrue(any("CCTV 연결 끊김" in text for _, text in self.alerts))
        self.claim(o)                                               # 감시가 없으므로 칸 바로 해제
        self.assertEqual(o["status"], "picked_up")
        self.assertEqual(self.state(n), "free")
        self.at(30)
        self.connect()
        self.assertTrue(self.hub.connected)
        self.assertIn("online", self.kinds())

    def test_offline_when_stream_closed(self):
        self.hub.unsubscribe("cctv", self.cctv_q)
        self.hub.tick(self.now)
        self.assertFalse(self.hub.connected)

    def test_authorized_slot_released_when_cctv_drops(self):
        o, n = self.ready()
        self.place(n)
        self.claim(o)
        self.assertEqual(self.state(n), "authorized")
        self.at(20)
        self.hub.tick(self.now)
        self.assertEqual(self.state(n), "free")

    def test_expired_while_offline_released_without_log_file(self):
        hub_log = self.tmp / "cctv_log.json"
        o, n = self.ready()
        self.hub.unsubscribe("cctv", self.cctv_q)
        self.at(31 * 60)
        self.hub.tick(self.now)
        self.orders.sweep(self.now)
        self.assertEqual(self.state(n), "free")
        self.assertTrue(hub_log.exists())                           # 끊김은 기록됨


class AlarmClipTest(HubBase):
    def make_alarm(self):
        o, n = self.ready()
        self.place(n)
        self.ev("slot_empty", n)
        self.tick(11)
        return next(iter(self.hub.alarms.values()))

    def test_verdict_records_and_deletes_clip(self):
        a = self.make_alarm()
        self.hub.save_clip(a["id"], "video", b"\0\0\0\x18ftypisom" + b"x" * 100)
        self.hub.save_clip(a["id"], "photo", b"\xff\xd8jpeg")
        self.assertTrue(self.hub.clip_path(a["id"], "video").exists())
        with self.assertRaises(ValueError):
            self.hub.verdict(a["id"], "guilty", "admin")
        self.hub.verdict(a["id"], "theft", "admin")
        self.assertEqual((a["status"], a["verdict"], a["judged_by"]), ("judged", "theft", "admin"))
        self.assertFalse(self.hub.clip_path(a["id"], "video").exists())
        self.assertFalse(self.hub.clip_path(a["id"], "photo").exists())
        with self.assertRaises(ValueError):
            self.hub.save_clip(a["id"], "video", b"late")              # 판정 뒤 늦게 온 영상은 받지 않음
        saved = json.loads((self.tmp / "cctv_log.json").read_text(encoding="utf-8"))
        self.assertEqual(saved["alarms"][a["id"]]["verdict"], "theft")

    def test_clip_deleted_after_keep_hours(self):
        a = self.make_alarm()
        self.hub.save_clip(a["id"], "video", b"\0\0\0\x18ftypisom")
        self.hub.purge_clips(self.now + 23 * 3600)
        self.assertTrue(self.hub.clip_path(a["id"], "video").exists())
        self.hub.purge_clips(self.now + 25 * 3600)
        self.assertFalse(self.hub.clip_path(a["id"], "video").exists())
        self.assertTrue(a["clip_expired"])
        self.assertIn(a["id"], self.hub.alarms)                       # 기록은 남음

    def test_clip_path_rejects_bad_ids(self):
        for bad in ("../../etc", "abc", "0123456789abcdeg", ""):
            self.assertIsNone(self.hub.clip_path(bad, "video"))
        self.assertIsNone(self.hub.clip_path("0123456789abcdef", "exe"))

    def test_startup_removes_orphan_clips(self):
        a = self.make_alarm()
        self.hub.save_clip(a["id"], "video", b"\0\0\0\x18ftypisom")
        clips = self.tmp / "clips"
        (clips / "ffffffffffffffff.mp4").write_bytes(b"orphan")
        (clips / f"{a['id']}.part").write_bytes(b"half")
        hub2 = self.new_hub()
        self.assertEqual(sorted(p.name for p in clips.iterdir()), [f"{a['id']}.mp4"])
        self.assertEqual(hub2.alarms[a["id"]]["status"], "open")


# ==================================================================== 서비스 · API (웹 흐름)
class ServiceFlowTest(unittest.TestCase):
    def setUp(self):
        clean_runtime()
        self.svc = PickupService(expire_min=30)
        self.svc.robot = FakeRobot()
        self.svc.cctv.token = "test-token"
        self.routes = {(r.path, tuple(sorted(r.methods))): r for r in pickup_api.build(self.svc).routes}
        self.croutes = {(r.path, tuple(sorted(r.methods))): r for r in cctv_api.build(self.svc).routes}

    def route(self, routes, path, method="GET"):
        return routes[(path, (method,))].endpoint

    def order_done(self, items=None):
        with self.svc.store.lock:
            o = self.svc.orders.new(items or {"cola": 1})
        self.svc.handle_status({"order_id": o["order_id"], "state": "done", "done": 1, "total": 1,
                                "picked": dict(o["items"]), "staff_items": {}})
        return self.svc.orders.get(o["order_id"])

    def my_view(self, o):
        return self.route(self.routes, "/api/pickup/order/{order_id}")(order_id=o["order_id"], secret=o["client_secret"])

    def kiosk(self, o):
        req = SimpleNamespace(client=SimpleNamespace(host="test"))
        return self.route(self.routes, "/api/pickup/verify", "POST")(VerifyReq(token=QR_PREFIX + o["pickup_token"]), req)

    def test_flow_without_cctv_connected(self):
        """CCTV 가 한 번도 안 붙어도: done → 칸 배정 · QR → 손님 화면 칸 번호 → 키오스크 수령 → 칸 해제"""
        o = self.order_done()
        self.assertEqual((o["status"], o["slot"]), ("ready_for_pickup", 1))
        v = self.my_view(o)
        self.assertEqual(v["pickup_slot"], 1)
        self.assertNotIn("slot_wait", [k for k, val in v.items() if val])
        res = self.kiosk(o)
        self.assertTrue(res["ok"])
        self.assertEqual(res["order"]["pickup_slot"], 1)            # 키오스크: "1번 칸에서 …"
        self.assertEqual(o["status"], "picked_up")
        self.assertIsNone(self.svc.cctv.slots[1]["order_id"])       # 감시가 없으니 바로 해제
        o2 = self.order_done()
        self.assertEqual(o2["slot"], 1)
        self.assertFalse((RUNTIME / "cctv_log.json").exists())     # CCTV 를 안 쓰면 기록 파일도 안 생김

    def test_both_slots_full_does_not_block_qr(self):
        a, b, c = self.order_done(), self.order_done(), self.order_done()
        self.assertEqual((a["slot"], b["slot"], c.get("slot")), (1, 2, None))
        self.assertEqual(c["status"], "ready_for_pickup")
        self.assertTrue(c["pickup_token"])
        v = self.my_view(c)
        self.assertIsNone(v["pickup_slot"])
        self.assertTrue(v["slot_wait"])
        self.assertTrue(self.kiosk(c)["ok"])                        # 칸이 없어도 수령은 됨
        self.assertNotIn(c["order_id"], self.svc.cctv.queue)

    def test_cctv_errors_do_not_break_orders(self):
        with mock.patch.object(self.svc.cctv, "assign", side_effect=RuntimeError("boom")), \
             mock.patch.object(self.svc.cctv, "on_picked_up", side_effect=RuntimeError("boom")):
            o = self.order_done()
            self.assertEqual(o["status"], "ready_for_pickup")
            self.assertTrue(self.kiosk(o)["ok"])
        self.svc.cctv = None                                        # 장부가 아예 없어도
        o = self.order_done()
        self.assertTrue(self.kiosk(o)["ok"])
        self.svc.cctv_tick()

    def test_thief_through_service_events(self):
        h = self.svc.cctv
        q = h.subscribe("cctv")
        self.addCleanup(h.unsubscribe, "cctv", q)
        now = time.time()
        self.svc.cctv_event({"type": "heartbeat"}, now)
        o = self.order_done()
        self.svc.cctv_event({"type": "slot_filled", "slot": 1, "t": now}, now)
        self.assertEqual(h.status(now)["slots"][0]["state"], "waiting")
        self.svc.cctv_event({"type": "slot_empty", "slot": 1, "t": now + 5}, now + 5)
        self.svc.cctv_event({"type": "heartbeat"}, now + 15)
        self.svc.cctv_tick(now + 15.1)
        self.assertEqual(len(h.alarms), 1)
        self.assertEqual(o["status"], "ready_for_pickup")
        self.assertTrue(any("CCTV 경보" in a["text"] for a in self.svc.store.alerts))

    def test_token_check(self):
        dep = [d.call for d in self.croutes[("/api/cctv/event", ("POST",))].dependant.dependencies][0]
        req = lambda tok: SimpleNamespace(headers={"x-cctv-token": tok} if tok is not None else {})  # noqa: E731
        self.assertIs(dep(req("test-token")), self.svc.cctv)
        for bad in ("wrong", "", None):
            with self.assertRaises(HTTPException) as cm:
                dep(req(bad))
            self.assertEqual(cm.exception.status_code, 401)
        self.svc.cctv.token = ""
        with self.assertRaises(HTTPException) as cm:
            dep(req("test-token"))
        self.assertEqual(cm.exception.status_code, 503)

    def test_admin_routes_need_admin(self):
        for path, method in (("/api/cctv/status", "GET"), ("/api/cctv/live-ticket", "POST"),
                             ("/api/cctv/alarm/{alarm_id}/{kind}", "GET")):
            deps = self.croutes[(path, (method,))].dependant.dependencies
            self.assertTrue(any(d.call.__name__ == "require_admin" for d in deps), path)
        self.assertFalse(self.svc.cctv.use_ticket("made-up"))
        t = self.svc.cctv.new_ticket()
        self.assertTrue(self.svc.cctv.use_ticket(t))
        self.assertFalse(self.svc.cctv.use_ticket(t))               # 한 번만

    def test_admin_verdict_route(self):
        h = self.svc.cctv
        now = time.time()
        q = h.subscribe("cctv")
        self.addCleanup(h.unsubscribe, "cctv", q)
        self.svc.cctv_event({"type": "heartbeat"}, now)
        self.order_done()
        self.svc.cctv_event({"type": "slot_filled", "slot": 1}, now)
        self.svc.cctv_event({"type": "slot_empty", "slot": 1, "t": now}, now)
        self.svc.cctv_event({"type": "heartbeat"}, now + 11)
        self.svc.cctv_tick(now + 11)
        aid = next(iter(h.alarms))
        with self.svc.store.lock:
            h.save_clip(aid, "video", b"\0\0\0\x18ftypisom" + b"0" * 64)
        f = self.route(self.croutes, "/api/cctv/alarm/{alarm_id}/{kind}")(alarm_id=aid, kind="video")
        self.assertEqual(f.media_type, "video/mp4")
        self.assertEqual(f.headers["cache-control"], "no-store, private")
        verdict = self.route(self.croutes, "/api/cctv/alarm/{alarm_id}/verdict", "POST")
        out = verdict(alarm_id=aid, req=CctvVerdictReq(verdict="false"), user={"username": "admin"})
        self.assertEqual(out["alarm"]["verdict"], "false")
        with self.assertRaises(HTTPException) as cm:
            self.route(self.croutes, "/api/cctv/alarm/{alarm_id}/{kind}")(alarm_id=aid, kind="video")
        self.assertEqual(cm.exception.status_code, 404)
        self.assertEqual(list(CCTV_CLIP_DIR.glob("*")), [])


# ==================================================================== 실제 서버 (HTTP · SSE · 업로드) — 웹을 --mock 으로 띄움
def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class HttpTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = Path(tempfile.mkdtemp(prefix="cctv_http_"))
        cls.port = free_port()
        env = {**os.environ, "PICKUP_RUNTIME_DIR": str(cls.rt), "PICKUP_CCTV_TOKEN": "http-token",
               "PICKUP_MOCK_PHOTO": "0", "PICKUP_PLAN_PRIORITY": "weight", "PICKUP_CCTV_SUSPECT_SEC": "1",
               "PICKUP_CCTV_OFFLINE_SEC": "8", "OPENAI_API_KEY": ""}
        cls.proc = subprocess.Popen([sys.executable, "web_server.py", "--mock", "--port", str(cls.port)], cwd=WEB, env=env,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        cls.base = f"http://127.0.0.1:{cls.port}"
        for _ in range(100):
            try:
                urllib.request.urlopen(cls.base + "/api/products", timeout=1)
                return
            except OSError:
                time.sleep(0.1)
        cls.proc.kill()
        raise RuntimeError("웹 서버가 뜨지 않음: " + cls.proc.stdout.read().decode(errors="replace")[-800:])

    @classmethod
    def tearDownClass(cls):
        cls.proc.terminate()
        try:
            cls.proc.wait(5)
        except subprocess.TimeoutExpired:
            cls.proc.kill()
        cls.proc.stdout.close()
        shutil.rmtree(cls.rt, ignore_errors=True)

    def call(self, path, body=None, token="http-token", ctype="application/json", method=None, bearer=None):
        data = json.dumps(body).encode() if isinstance(body, dict) else body
        req = urllib.request.Request(self.base + path, data=data, method=method)
        if token is not None:
            req.add_header("X-CCTV-Token", token)
        if bearer:
            req.add_header("Authorization", "Bearer " + bearer)
        if data is not None:
            req.add_header("Content-Type", ctype)
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                raw = r.read()
                return r.status, (json.loads(raw) if r.headers.get_content_type() == "application/json" else raw)
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    def test_end_to_end_thief_with_clip_upload(self):
        self.assertEqual(self.call("/api/cctv/state", token="nope")[0], 401)
        st, admin = self.call("/api/login", {"username": "admin", "password": "admin1234"}, token=None)
        self.assertEqual(st, 200)
        tok = admin["token"]
        self.assertEqual(self.call("/api/cctv/status", token=None)[0], 401)
        # CCTV 스트림 연결 (SSE) — 첫 이벤트는 state
        req = urllib.request.Request(self.base + "/api/cctv/stream", headers={"X-CCTV-Token": "http-token"})
        stream = urllib.request.urlopen(req, timeout=10)
        self.addCleanup(stream.close)

        def next_event(want, limit=15):
            kind, end = None, time.time() + limit
            while time.time() < end:
                line = stream.readline().decode().rstrip("\n")
                if line.startswith("event:"):
                    kind = line[6:].strip()
                elif line.startswith("data:") and kind == want:
                    return json.loads(line[5:])
            raise AssertionError(f"{want} 이벤트가 안 옴")
        self.assertIn("slots", next_event("state"))
        self.assertEqual(self.call("/api/cctv/event", {"type": "heartbeat"})[0], 200)
        # 주문 (mock 로봇이 done 까지) → 1번 칸 ready
        st, o = self.call("/api/order", {"items": {"cola": 1}}, token=None)
        self.assertEqual(st, 200, o)
        ready = next_event("ready", limit=30)
        self.assertEqual(ready["slot"], 1)
        self.call("/api/cctv/event", {"type": "slot_filled", "slot": 1})
        self.call("/api/cctv/event", {"type": "slot_empty", "slot": 1, "t": time.time()})
        alarm = next_event("alarm", limit=10)                     # 의심 1초 (테스트 설정) 뒤
        self.assertEqual(alarm["slot"], 1)
        aid = alarm["alarm_id"]
        # CCTV 가 영상 · 사진을 올림
        self.assertEqual(self.call(f"/api/cctv/clip/{aid}?kind=video", b"not mp4", ctype="video/mp4")[0], 400)
        self.assertEqual(self.call(f"/api/cctv/clip/{aid}?kind=video", b"x", ctype="text/plain")[0], 415)
        mp4 = b"\0\0\0\x18ftypisom" + b"\0" * 200
        self.assertEqual(self.call(f"/api/cctv/clip/{aid}?kind=video", mp4, ctype="video/mp4")[0], 200)
        self.assertEqual(self.call(f"/api/cctv/clip/{aid}?kind=photo", b"\xff\xd8\xff" + b"0" * 50, ctype="image/jpeg")[0], 200)
        st, status = self.call("/api/cctv/status", token=None, bearer=tok)
        self.assertEqual(st, 200)
        self.assertTrue(status["connected"])
        self.assertEqual(status["open_alarms"], 1)
        st, raw = self.call(f"/api/cctv/alarm/{aid}/video", token=None, bearer=tok)
        self.assertEqual((st, raw), (200, mp4))
        self.assertEqual(self.call(f"/api/cctv/alarm/{aid}/video", token=None)[0], 401)
        # 실시간 화면: 티켓 없이 403, 티켓으로 MJPEG
        self.assertEqual(self.call("/api/cctv/live", token=None)[0], 403)
        self.assertEqual(self.call("/api/cctv/frame", b"\xff\xd8\xff" + b"1" * 30, ctype="image/jpeg")[0], 200)
        st, t = self.call("/api/cctv/live-ticket", {}, token=None, bearer=tok)
        live = urllib.request.urlopen(self.base + t["url"], timeout=5)
        self.assertTrue(live.headers["Content-Type"].startswith("multipart/x-mixed-replace"))
        self.assertEqual(live.readline(), b"--frame\r\n")
        self.assertEqual(next_event("live")["on"], True)             # CCTV 에 '보는 사람 있음'
        live.close()
        # 판정 → 영상 삭제
        st, out = self.call(f"/api/cctv/alarm/{aid}/verdict", {"verdict": "theft"}, token=None, bearer=tok)
        self.assertEqual((st, out["alarm"]["verdict"]), (200, "theft"))
        self.assertEqual(self.call(f"/api/cctv/alarm/{aid}/video", token=None, bearer=tok)[0], 404)
        self.assertEqual(list((self.rt / "cctv_clips").glob("*")), [])
        # 끊김: 스트림을 닫으면 관리자 화면에 연결 끊김
        stream.close()
        for _ in range(60):
            st, status = self.call("/api/cctv/status", token=None, bearer=tok)
            if not status["connected"]:
                break
            time.sleep(0.25)
        self.assertFalse(status["connected"])
        self.assertTrue(status["disconnected_at"])


if __name__ == "__main__":
    unittest.main()
