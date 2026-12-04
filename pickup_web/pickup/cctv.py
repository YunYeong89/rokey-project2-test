"""픽업대 CCTV 장부 + 비교 규칙 (웹 쪽). 카메라 · mediapipe 는 여기서 쓰지 않음 (cctv/ 폴더의 별도 프로세스)

CCTV 는 사실만 보냄: 사람 있음/없음, 칸마다 바구니 있음/없음 (가림 · 1.5초 안정화는 CCTV 가 함)
웹이 자기 장부(어느 칸에 어떤 주문, QR 허가)와 비교해서 정상 / 확인 필요 / 의심 → 경보를 정함. 최종 판단은 관리자

칸 장부 (slot)
  done → 빈 칸 배정 (1번 먼저, 둘 다 차 있으면 대기열). 주문 기록에 slot · slot_released_at
  slot_filled (배정된 칸)        → 놓임 확인 = 수령 대기
  slot_filled (빈 칸)            → 관리자 화면에만 "확인 필요"
  QR 수령 (claim)                → 주문은 바로 수령 완료 (지금 그대로). 칸은 CCTV_AUTH_SEC 동안 허가
  slot_empty, 허가 안             → 정상 수령 → 칸 해제 (대기 주문 배정)
  slot_empty, 만료 주문            → 경보 없이 "직원 정리"로 기록, 칸 해제
  slot_empty, 허가 없음            → 의심: CCTV_SUSPECT_SEC 안에 QR → 정상 / 다시 놓임 → 취소 / 지나면 경보
  허가 시간이 지났는데 칸이 그대로   → "확인 필요"만 (그 뒤 허가 없이 비면 의심 → 경보)
  착오 (QR 찍고 다른 칸)           → CCTV_MISTAKE_ENABLED 일 때만 CCTV_MISTAKE_SEC 유예 (지금은 꺼짐 → 일반 의심)

CCTV 가 연결 안 됨 (heartbeat 없음 · 스트림 끊김): 감시가 없으므로 QR 수령 · 만료 때 칸을 바로 해제
  (주문 · QR · 수령 흐름은 CCTV 와 상관없이 그대로). 끊긴 시각은 기록 · 관리자 화면 맨 위에 표시

잠금: 장부 메서드는 항상 store.lock 안에서 (Orders 처럼). SSE 구독 · 실시간 프레임 · 티켓은 자기 lock
"""
import json
import queue
import secrets
import threading
import time
from pathlib import Path

from .config import (CCTV_AUTH_SEC, CCTV_CLIP_DIR, CCTV_CLIP_KEEP_HOURS, CCTV_CLIP_POST_SEC, CCTV_CLIP_PRE_SEC,
                     CCTV_LIVE_TICKET_SEC, CCTV_LOG_MAX, CCTV_MISTAKE_ENABLED, CCTV_MISTAKE_SEC, CCTV_OFFLINE_SEC,
                     CCTV_SLOTS, CCTV_SUSPECT_SEC, CCTV_TOKEN, RUNTIME)

LOG_FILE = RUNTIME / "cctv_log.json"     # 파일 하나 (다른 테스트 setUp 이 RUNTIME 의 파일을 unlink 로 지움 — 폴더 금지)
VERDICTS = {"normal": "정상", "theft": "도난", "false": "오인식"}
CLIP_KINDS = {"video": ".mp4", "photo": ".jpg"}
EVENT_TYPES = ("heartbeat", "person_in", "person_out", "slot_filled", "slot_empty")
STATE_TXT = {"free": "비어 있음", "assigned": "놓이기 기다림", "waiting": "수령 대기", "authorized": "QR 확인 · 가져가는 중",
             "suspect": "의심 (QR 없이 비었음)", "mistake": "착오 (다른 칸)", "expired": "만료 · 직원 정리 필요"}


def _alarm_id_ok(aid):
    return isinstance(aid, str) and len(aid) == 16 and all(c in "0123456789abcdef" for c in aid)


class CctvHub:
    def __init__(self, orders, token=CCTV_TOKEN, slots=CCTV_SLOTS, log_file=LOG_FILE, clip_dir=CCTV_CLIP_DIR,
                 alert=None, auth_sec=CCTV_AUTH_SEC, suspect_sec=CCTV_SUSPECT_SEC, mistake_sec=CCTV_MISTAKE_SEC,
                 mistake_enabled=CCTV_MISTAKE_ENABLED, offline_sec=CCTV_OFFLINE_SEC,
                 keep_hours=CCTV_CLIP_KEEP_HOURS, pre_sec=CCTV_CLIP_PRE_SEC, post_sec=CCTV_CLIP_POST_SEC, now=None):
        self.orders = orders
        self.token = token or ""
        self.log_file = Path(log_file)
        self.clip_dir = Path(clip_dir)
        self.alert = alert or (lambda level, text: None)
        self.auth_sec, self.suspect_sec, self.mistake_sec = auth_sec, suspect_sec, mistake_sec
        self.mistake_enabled, self.offline_sec, self.keep_hours = mistake_enabled, offline_sec, keep_hours
        self.pre_sec, self.post_sec = pre_sec, post_sec
        self.slots = {n: self._free(n) for n in slots}
        self.queue = []                 # 칸이 빌 때까지 기다리는 주문 id (배정 순서)
        self.connected = False
        self.last_seen = None           # 마지막 CCTV 신호 시각
        self.disconnected_at = None     # 마지막으로 끊긴 시각 (한 번도 연결된 적 없으면 None)
        self.connected_at = None
        self.person = False
        self.log = []                   # 관리자 화면 기록 [{t, kind, text, slot, order_id, code}]
        self.alarms = {}                # alarm_id -> 경보
        self._sub_lock = threading.Lock()
        self._subs = {"cctv": [], "admin": []}
        self._frame_lock = threading.Lock()
        self.frame = None               # (받은 시각, jpeg) 실시간 화면 최신 1장 (녹화 안 함)
        self.live_viewers = 0
        self.tickets = {}               # 실시간 화면 1회 티켓 -> 만료 시각
        self._last_purge = 0
        self._load()
        self._rebuild(time.time() if now is None else now)

    # ------------------------------------------------------------ 저장 (기록 · 경보만. 칸은 주문 기록에서 다시 만듦)
    @staticmethod
    def _free(n):
        return {"slot": n, "order_id": None, "code": None, "placed": False, "placed_at": None, "filled": None,
                "auth_until": None, "expired": False, "suspect": None, "check": None}

    def _load(self):
        try:
            saved = json.loads(self.log_file.read_text(encoding="utf-8"))
            self.log = saved.get("log", [])[-CCTV_LOG_MAX:]
            self.alarms = {k: v for k, v in saved.get("alarms", {}).items() if _alarm_id_ok(k)}
            self.disconnected_at = saved.get("disconnected_at")
        except FileNotFoundError:
            pass
        except Exception as e:
            print(f"[cctv] {self.log_file.name} 읽기 실패 ({e}) -> 빈 기록으로 시작")

    def _save(self):
        try:
            self.log_file.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.log_file.with_suffix(".tmp")
            tmp.write_text(json.dumps({"log": self.log[-CCTV_LOG_MAX:], "alarms": self.alarms,
                                       "disconnected_at": self.disconnected_at}, ensure_ascii=False, indent=1),
                           encoding="utf-8")
            tmp.replace(self.log_file)
        except OSError as e:
            print(f"[cctv] 기록 저장 실패: {e}")

    def _rebuild(self, now):
        """서버 시작: 주문 기록의 slot 으로 칸 장부를 다시 만듦 (수령 대기 · 만료 주문만. 수령한 주문의 칸은 해제)"""
        changed = False
        for o in sorted(self.orders.orders.values(), key=lambda o: o.get("ready_at") or 0):
            n = o.get("slot")
            if o.get("slot_wait") and o["status"] == "ready_for_pickup":
                self.queue.append(o["order_id"])
                continue
            if n is None or o.get("slot_released_at"):
                continue
            s = self.slots.get(n)
            if o["status"] in ("ready_for_pickup", "expired") and s is not None and s["order_id"] is None:
                s.update(order_id=o["order_id"], code=o.get("pickup_code"), expired=o["status"] == "expired")
            else:
                o["slot_released_at"] = now
                changed = True
        if changed:
            self.orders.save()
        self.purge_clips(now, startup=True)

    def _log(self, kind, text, now, slot=None, o=None, save=True):
        self.log.append({"t": now, "kind": kind, "text": text, "slot": slot,
                         "order_id": (o or {}).get("order_id"), "code": (o or {}).get("pickup_code")})
        del self.log[:-CCTV_LOG_MAX]
        print(f"[cctv] {text}")
        if save:
            self._save()
        self._push("admin", {"type": "changed"})

    # ------------------------------------------------------------ SSE 구독 (CCTV / 관리자 화면)
    def subscribe(self, who):
        q = queue.Queue(maxsize=500)
        with self._sub_lock:
            self._subs[who].append(q)
        return q

    def unsubscribe(self, who, q):
        with self._sub_lock:
            if q in self._subs[who]:
                self._subs[who].remove(q)

    def n_subs(self, who):
        with self._sub_lock:
            return len(self._subs[who])

    def _push(self, who, msg):
        with self._sub_lock:
            subs = list(self._subs[who])
        for q in subs:
            try:
                q.put_nowait(msg)
            except queue.Full:            # 읽지 않는 구독자 (끊겼는데 아직 정리 안 됨) — 버림
                pass

    # ------------------------------------------------------------ 연결 상태
    def seen(self, now):
        """CCTV 신호 (heartbeat · 이벤트 · 스트림 연결 · 상태 조회)"""
        self.last_seen = now
        if not self.connected:
            self.connected = True
            self.connected_at = now
            gap = f" (끊긴 지 {int(now - self.disconnected_at)}초)" if self.disconnected_at else ""
            self._log("online", f"CCTV 연결됨{gap}", now)

    def _check_connection(self, now):
        if not self.connected:
            return
        if self.last_seen is None or now - self.last_seen > self.offline_sec or self.n_subs("cctv") == 0:
            self.connected = False
            self.disconnected_at = now
            self.person = False
            self._log("offline", "CCTV 연결 끊김 (도난 감지 꺼짐)", now)
            self.alert("warn", "CCTV 연결 끊김 — 픽업대 도난 감지가 꺼졌어요")
            for s in self.slots.values():   # QR 허가를 받은 칸은 비는 것을 볼 수 없으므로 해제
                if s["order_id"] is not None and s["auth_until"]:
                    self._release(s["slot"], now)

    # ------------------------------------------------------------ 칸 배정 · 해제
    def assign(self, o, now=None):
        """done → 빈 칸 배정 (store.lock 안에서). 배정한 칸 번호, 대기열이면 None"""
        now = time.time() if now is None else now
        if o.get("status") != "ready_for_pickup":
            return None
        oid = o["order_id"]
        for s in self.slots.values():
            if s["order_id"] == oid:
                return s["slot"]
        if oid in self.queue:
            return None
        for n in sorted(self.slots):
            if self.slots[n]["order_id"] is None:
                self._occupy(n, o, now)
                return n
        self.queue.append(oid)
        o.update(slot=None, slot_wait=True)
        self.orders.save()
        self._push("admin", {"type": "changed"})
        return None

    def _occupy(self, n, o, now):
        s = self.slots[n]
        filled = s["filled"]
        s.update(self._free(n), order_id=o["order_id"], code=o.get("pickup_code"), filled=filled)
        o.update(slot=n, slot_wait=False, slot_released_at=None)
        self.orders.save()
        self._push("cctv", {"type": "ready", "order_id": o["order_id"], "code": o.get("pickup_code"), "slot": n})
        self._push("admin", {"type": "changed"})

    def _release(self, n, now):
        """칸 해제 → 기다리는 주문 배정. CCTV 에는 picked_up (수령한 주문) / released (그 밖)"""
        s = self.slots[n]
        o = self.orders.get(s["order_id"]) if s["order_id"] is not None else None
        if o is not None:
            o["slot_released_at"] = now
            self.orders.save()
            self._push("cctv", {"type": "picked_up" if o["status"] == "picked_up" else "released",
                                "order_id": o["order_id"], "code": o.get("pickup_code"), "slot": n})
        filled = s["filled"]
        self.slots[n] = {**self._free(n), "filled": filled}
        while self.queue:
            nxt = self.orders.get(self.queue.pop(0))
            if nxt is not None and nxt["status"] == "ready_for_pickup":
                self._occupy(n, nxt, now)
                break
        self._push("admin", {"type": "changed"})

    def _slot_of(self, o):
        n = o.get("slot")
        s = self.slots.get(n)
        return s if s is not None and s["order_id"] == o["order_id"] else None

    def _unqueue(self, o):
        if o["order_id"] in self.queue:
            self.queue.remove(o["order_id"])
            o["slot_wait"] = False
            self.orders.save()

    # ------------------------------------------------------------ 웹 주문 흐름 → 장부 (PickupService 콜백, store.lock 안)
    def on_picked_up(self, o, now=None):
        """키오스크 QR 수령. 주문은 이미 수령 완료 — 칸은 허가 (CCTV 가 없으면 바로 해제)"""
        now = time.time() if now is None else now
        self._unqueue(o)
        s = self._slot_of(o)
        if s is None:
            return
        n = s["slot"]
        if s["suspect"]:                                   # 먼저 집어 가고 유예 안에 QR → 정상
            self._log("late_qr", f"{n}번 칸 {o['pickup_code']}: 가져간 뒤 QR 확인 → 정상 수령", now, n, o)
            self._release(n, now)
            return
        if not self.connected:
            self._release(n, now)
            return
        s.update(auth_until=now + self.auth_sec, check=None)
        self._push("cctv", {"type": "authorized", "order_id": o["order_id"], "code": o.get("pickup_code"), "slot": n,
                            "valid_sec": self.auth_sec, "until": s["auth_until"]})
        self._push("admin", {"type": "changed"})

    def on_expired(self, o, now=None):
        now = time.time() if now is None else now
        self._unqueue(o)
        s = self._slot_of(o)
        if s is None:
            return
        n = s["slot"]
        if not self.connected or not s["placed"] or s["filled"] is False:
            self._release(n, now)                          # 감시 없음 · 놓인 적 없음 · 이미 비었음 → 정리할 것 없음
            return
        s["expired"] = True
        self._push("cctv", {"type": "expired", "order_id": o["order_id"], "code": o.get("pickup_code"), "slot": n})
        self._push("admin", {"type": "changed"})

    # ------------------------------------------------------------ CCTV → 웹 (사실)
    def event(self, ev, now=None):
        """POST /api/cctv/event. ev = {"type", "slot"?, "t"?(바뀐 시각, CCTV 시계)}. 결과 {"ok", ...}"""
        now = time.time() if now is None else now
        kind = ev.get("type")
        if kind not in EVENT_TYPES:
            raise ValueError(f"모르는 이벤트: {kind}")
        self.seen(now)
        if kind == "heartbeat":
            if "person" in ev and ev["person"] is not None:
                self.person = bool(ev["person"])
            return {"ok": True}
        if kind in ("person_in", "person_out"):
            self.person = kind == "person_in"
            self._push("admin", {"type": "changed"})
            return {"ok": True}
        n = ev.get("slot")
        if n not in self.slots:
            raise ValueError(f"없는 칸: {n}")
        t = ev.get("t")
        t = t if isinstance(t, (int, float)) and abs(t - now) < 30 else now     # 같은 PC 시계. 이상하면 받은 시각
        return self.slot_filled(n, t, now) if kind == "slot_filled" else self.slot_empty(n, t, now)

    def slot_filled(self, n, t, now):
        s = self.slots[n]
        s["filled"] = True
        o = self.orders.get(s["order_id"]) if s["order_id"] is not None else None
        if s["suspect"]:
            s["suspect"] = None
            self._log("returned", f"{n}번 칸에 다시 놓임 → 의심 취소", now, n, o)
            return {"ok": True, "result": "returned"}
        if o is None:
            s["check"] = "빈 칸인데 물건이 있어요"
            self._log("check", f"{n}번 칸: 배정된 주문이 없는데 물건이 있어요 (확인 필요)", now, n)
            return {"ok": True, "result": "check"}
        if not s["placed"]:
            s.update(placed=True, placed_at=t, check=None)
            self._push("admin", {"type": "changed"})
            return {"ok": True, "result": "placed"}
        return {"ok": True, "result": "same"}

    def slot_empty(self, n, t, now):
        s = self.slots[n]
        s["filled"] = False
        if s["order_id"] is None:
            s["check"] = None
            self._push("admin", {"type": "changed"})
            return {"ok": True, "result": "free"}
        o = self.orders.get(s["order_id"])
        code = s["code"]
        if not s["placed"] or s["suspect"]:                # 아직 놓인 적 없음 (시작할 때 상태) · 이미 의심 중
            self._push("admin", {"type": "changed"})
            return {"ok": True, "result": "ignored"}
        if s["auth_until"] and t <= s["auth_until"]:
            self._log("picked", f"{n}번 칸 {code}: QR 확인 뒤 가져감 → 정상 수령", now, n, o)
            self._release(n, now)
            return {"ok": True, "result": "picked"}
        if s["expired"] or (o is not None and o["status"] == "expired"):
            self._log("staff_clear", f"{n}번 칸 {code}: 만료 주문 바구니를 치움 (직원 정리)", now, n, o)
            self._release(n, now)
            return {"ok": True, "result": "staff_clear"}
        other_auth = any(x["auth_until"] and t <= x["auth_until"] for x in self.slots.values() if x is not s)
        if self.mistake_enabled and other_auth:
            s["suspect"] = {"since": t, "deadline": t + self.mistake_sec, "kind": "mistake"}
            self._log("mistake", f"{n}번 칸 {code}: QR 은 다른 칸인데 이 칸이 비었어요 (착오 · {int(self.mistake_sec)}초 유예)",
                      now, n, o)
            return {"ok": True, "result": "mistake"}
        s["suspect"] = {"since": t, "deadline": t + self.suspect_sec, "kind": "suspect"}
        why = "QR 허가 시간이 지난 뒤" if s["check"] else "QR 없이"
        self._log("suspect", f"{n}번 칸 {code}: {why} 비었어요 → {int(self.suspect_sec)}초 안에 QR 이 없으면 경보", now, n, o)
        return {"ok": True, "result": "suspect"}

    # ------------------------------------------------------------ 시간 (0.5초마다, store.lock 안)
    def tick(self, now=None):
        now = time.time() if now is None else now
        self._check_connection(now)
        for n, s in self.slots.items():
            sus = s["suspect"]
            if sus and now >= sus["deadline"]:
                self._alarm(n, now)
            elif s["auth_until"] and now > s["auth_until"] and s["order_id"] is not None:
                o = self.orders.get(s["order_id"])
                s["auth_until"] = None
                if s["filled"] is False:                    # 놓쳤던 빔 — 이미 비어 있음
                    self._release(n, now)
                else:
                    s["check"] = f"QR 확인 뒤 {int(self.auth_sec)}초가 지났는데 아직 칸에 있어요"
                    self._log("check", f"{n}번 칸 {s['code']}: {s['check']} (확인 필요)", now, n, o)
        with self._frame_lock:
            self.tickets = {k: v for k, v in self.tickets.items() if v > now}
        if now - self._last_purge > 60:
            self._last_purge = now
            self.purge_clips(now)

    def _alarm(self, n, now):
        s = self.slots[n]
        sus = s["suspect"]
        o = self.orders.get(s["order_id"]) if s["order_id"] is not None else None
        aid = secrets.token_hex(8)
        a = {"id": aid, "slot": n, "order_id": s["order_id"], "code": s["code"], "kind": sus["kind"],
             "empty_at": sus["since"], "created_at": now, "status": "open", "verdict": None,
             "video": False, "photo": False, "cctv_online": self.connected}
        self.alarms[aid] = a
        what = "착오가 풀리지 않음" if sus["kind"] == "mistake" else f"QR 없이 비고 {int(self.suspect_sec)}초 지남"
        self._log("alarm", f"🚨 경보: {n}번 칸 {s['code'] or ''} — {what} (관리자 확인 요청)", now, n, o)
        self.alert("error", f"CCTV 경보: {n}번 칸 {s['code'] or ''} — 관리자 확인 요청")
        self._push("cctv", {"type": "alarm", "alarm_id": aid, "slot": n, "code": s["code"], "empty_at": sus["since"],
                            "pre_sec": self.pre_sec, "post_sec": self.post_sec})
        self._push("admin", {"type": "alarm", "alarm": a})
        self._release(n, now)
        return a

    # ------------------------------------------------------------ CCTV 시작 · 재연결 때 한 번에
    def cctv_state(self, now):
        return {"now": now, "connected": self.connected, "live": self.live_viewers > 0,
                "clip": {"pre_sec": self.pre_sec, "post_sec": self.post_sec},
                "slots": [{"slot": n, "order_id": s["order_id"], "code": s["code"], "expired": s["expired"],
                           "authorized_until": s["auth_until"]} for n, s in sorted(self.slots.items())]}

    # ------------------------------------------------------------ 관리자 화면
    def slot_state(self, s, now):
        if s["order_id"] is None:
            return "free"
        if s["suspect"]:
            return s["suspect"]["kind"]
        if s["auth_until"] and now <= s["auth_until"]:
            return "authorized"
        if s["expired"]:
            return "expired"
        return "waiting" if s["placed"] else "assigned"

    def status(self, now):
        slots = []
        for n, s in sorted(self.slots.items()):
            st = self.slot_state(s, now)
            sus = s["suspect"]
            slots.append({"slot": n, "state": st, "state_text": STATE_TXT[st], "order_id": s["order_id"],
                          "code": s["code"], "filled": s["filled"], "placed": s["placed"], "check": s["check"],
                          "auth_left": max(0, s["auth_until"] - now) if s["auth_until"] else None,
                          "suspect_left": max(0, sus["deadline"] - now) if sus else None})
        queue_codes = [(self.orders.get(oid) or {}).get("pickup_code") for oid in self.queue]
        alarms = sorted(self.alarms.values(), key=lambda a: -a["created_at"])[:40]
        return {"now": now, "connected": self.connected, "token_set": bool(self.token),
                "ever_connected": self.connected_at is not None or self.disconnected_at is not None,
                "disconnected_at": self.disconnected_at, "connected_at": self.connected_at,
                "last_seen": self.last_seen, "person": self.person if self.connected else None,
                "slots": slots, "queue": queue_codes, "alarms": alarms, "log": self.log[-60:][::-1],
                "open_alarms": sum(a["status"] == "open" for a in self.alarms.values()),
                "config": {"auth_sec": self.auth_sec, "suspect_sec": self.suspect_sec,
                           "mistake_enabled": self.mistake_enabled, "mistake_sec": self.mistake_sec,
                           "pre_sec": self.pre_sec, "post_sec": self.post_sec, "keep_hours": self.keep_hours}}

    def verdict(self, aid, verdict, user, now=None):
        now = time.time() if now is None else now
        a = self.alarms.get(aid)
        if a is None:
            raise KeyError(aid)
        if verdict not in VERDICTS:
            raise ValueError("판정은 normal / theft / false")
        a.update(status="judged", verdict=verdict, judged_by=user, judged_at=now)
        self._delete_clip(a)
        self._log("verdict", f"경보 판정: {a['slot']}번 칸 {a['code'] or ''} → {VERDICTS[verdict]} ({user}) · 영상 삭제", now,
                  a["slot"], self.orders.get(a["order_id"]) if a["order_id"] is not None else None)
        return a

    def clear_slot(self, n, user, now=None):
        """관리자가 칸을 직접 비움 (CCTV 가 놓쳤을 때 등)"""
        now = time.time() if now is None else now
        s = self.slots.get(n)
        if s is None:
            raise KeyError(n)
        o = self.orders.get(s["order_id"]) if s["order_id"] is not None else None
        self._log("manual", f"{n}번 칸을 관리자가 비움 ({user})", now, n, o)
        if s["order_id"] is None:
            s["check"] = None
            return
        self._release(n, now)

    # ------------------------------------------------------------ 경보 영상 · 사진 (RUNTIME/cctv_clips)
    def clip_path(self, aid, kind):
        if not _alarm_id_ok(aid) or kind not in CLIP_KINDS:
            return None
        return self.clip_dir / f"{aid}{CLIP_KINDS[kind]}"

    def save_clip(self, aid, kind, data):
        a = self.alarms.get(aid)
        path = self.clip_path(aid, kind)
        if a is None or path is None:
            raise KeyError(aid)
        if a["status"] != "open":
            raise ValueError("이미 판정한 경보")
        self.clip_dir.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".part")
        tmp.write_bytes(data)
        tmp.replace(path)
        a[kind] = True
        self._save()
        self._push("admin", {"type": "changed"})

    def _delete_clip(self, a):
        for kind in CLIP_KINDS:
            p = self.clip_path(a["id"], kind)
            if p is not None:
                p.unlink(missing_ok=True)
            a[kind] = False
        self._save()

    def purge_clips(self, now, startup=False):
        """KEEP_HOURS 지난 경보 영상 삭제 (경보 기록은 남김). 시작 때는 기록에 없는 파일 · 쓰다 만 파일도"""
        try:
            for a in self.alarms.values():
                if (a.get("video") or a.get("photo")) and now - a["created_at"] > self.keep_hours * 3600:
                    self._delete_clip(a)
                    a["clip_expired"] = True
            if len(self.alarms) > 200:                       # 오래된 경보 기록 정리
                for aid in sorted(self.alarms, key=lambda k: self.alarms[k]["created_at"])[:-200]:
                    self._delete_clip(self.alarms.pop(aid))
            if startup and self.clip_dir.exists():
                for p in self.clip_dir.iterdir():
                    a = self.alarms.get(p.stem)
                    if p.suffix == ".part" or a is None or not a.get("video" if p.suffix == ".mp4" else "photo"):
                        p.unlink(missing_ok=True)
        except OSError as e:
            print(f"[cctv] 경보 영상 정리 실패: {e}")

    # ------------------------------------------------------------ 실시간 화면 (자기 lock — store.lock 필요 없음)
    def set_frame(self, jpeg, now=None):
        with self._frame_lock:
            self.frame = (time.time() if now is None else now, jpeg)

    def get_frame(self):
        with self._frame_lock:
            return self.frame

    def live_add(self, d):
        with self._frame_lock:
            before = self.live_viewers
            self.live_viewers = max(0, before + d)
            after = self.live_viewers
        if (before > 0) != (after > 0):
            self._push("cctv", {"type": "live", "on": after > 0})

    def new_ticket(self, now=None):
        now = time.time() if now is None else now
        with self._frame_lock:
            t = secrets.token_urlsafe(18)
            self.tickets[t] = now + CCTV_LIVE_TICKET_SEC
            return t

    def use_ticket(self, t, now=None):
        now = time.time() if now is None else now
        with self._frame_lock:
            exp = self.tickets.pop(t, None) if isinstance(t, str) else None
        return exp is not None and exp > now
