"""주문 하나 = 키워드 목록을 물건마다 "자리 준비 → 잡기 → 놓기" 로 반복 (ROS 없음 — 단위 테스트 대상)

  runner = Runner(picker, placer, Labels(), JobLog(), on_progress=...)
  ok, message = runner.submit(order_id, ["coke", "coke", "bag_snack"])

물건마다:  checkpoint(pause 면 여기서 대기, 빈손) → placer.prepare(빈손) → picker.pick → placer.place
주문 시작에 placer.start_order(빈손), 끝에 placer.finish_order(empty_hand) — 빈손일 때만 대기 자세로 갈 수 있음

안전 규칙 (사람이 확인해야 하는 상황이면 건너뛰지 않고 멈춤)
  - 잡기 전 단계 실패 (stage=before_grasp, grip_detected 아님): 한 번 더 → 그래도 실패면 그 물건 건너뜀
  - "들고 있을 수 있음" → 멈추고 실패로 대답, holding=True:
      잡은 뒤 단계 실패 · grip_detected=true 인 실패 · stage 를 모름 · 시간 초과 · 결과 없음(예외) · 놓기 실패 ·
      자리 준비(prepare) 중 예외/시간 초과 (봉투 안 물건을 옮기다 멈췄을 수 있음)
  - 자리 없음 (prepare 가 False): 잡기 전이라 안전 → 건너뜀
  - 처리 중 새 주문 → 바로 "busy" / 멈춘 뒤(holding) 새 주문 → 거절 (handed_over 로 사람이 빈손을 확인할 때까지)
대답: success = 모두 담음. message = JSON {"picked": {상품 id: 개수}, "skipped": [{pid, keyword, reason}], "reason", "holding"}
"""
import json
import threading
import time
from dataclasses import dataclass

BEFORE = "before_grasp"     # 잡기 전 단계에서 실패 (그리퍼를 닫기 전) — 빈손
AFTER = "after_grasp"       # 잡기 동작을 시작한 뒤 (물건을 들었을 수 있음)
UNKNOWN = "unknown"


@dataclass
class Item:
    order_id: int
    index: int              # 1부터
    total: int
    keyword: str
    pid: object             # 웹 상품 id (키워드 표에 없으면 None)
    name: str               # 한글 이름 (로그 · 사람 안내)
    instruction: str        # 원준 CLIP 문장

    @property
    def label(self):
        return f"{self.name}, {self.index}/{self.total}"


class StepTimeout(Exception):
    pass


def call_with_timeout(fn, timeout, *args):
    """fn(*args) 를 따로 스레드에서 → 결과. timeout 초가 지나면 StepTimeout (그 스레드는 멈출 수 없으니 cancel 로 알림)"""
    box = {}

    def run():
        try:
            box["value"] = fn(*args)
        except BaseException as e:          # noqa: BLE001 — 그대로 호출한 쪽에 다시 올림
            box["error"] = e
    t = threading.Thread(target=run, daemon=True, name=f"step-{getattr(fn, '__name__', 'fn')}")
    t.start()
    t.join(timeout)
    if t.is_alive():
        raise StepTimeout(f"{timeout:g}초 안에 끝나지 않음")
    if "error" in box:
        raise box["error"]
    return box.get("value")


def _cancel(obj):
    fn = getattr(obj, "cancel", None)
    if fn:
        try:
            fn()
        except Exception:                   # noqa: BLE001
            pass


class Runner:
    def __init__(self, picker, placer, labels, log, pick_timeout=300.0, place_timeout=180.0, prepare_timeout=120.0,
                 pick_retries=1, on_progress=None):
        self.picker, self.placer, self.labels, self.log = picker, placer, labels, log
        self.pick_timeout, self.place_timeout, self.prepare_timeout = pick_timeout, place_timeout, prepare_timeout
        self.pick_retries = pick_retries
        self.on_progress = on_progress          # on_progress({order_id, current, done, total, message, paused}) — /order_status 용
        self._busy = threading.Lock()
        self._cv = threading.Condition()
        self.paused = False
        self.holding = False                    # 물건을 들고 있음 / 들고 있을 수 있음
        self.hold_reason = ""
        self.state = "idle"                     # idle / picking / paused / stopped(사람 확인 필요)
        self.step = None                        # prepare / pick / place
        self.order_id, self.done, self.total, self.current = None, 0, 0, None

    # ------------------------------------------------------------ 상태 · 명령 (ROS 층이 아무 스레드에서나 부름)
    def status(self):
        return {"state": self.state, "order_id": self.order_id, "done": self.done, "total": self.total,
                "current": self.current, "paused": self.paused, "holding": self.holding, "step": self.step,
                "reason": self.hold_reason}

    def pause(self):
        with self._cv:
            self.paused = True
            self._cv.notify_all()
        self.log.event("pause", "⏸ 일시 정지 요청 — 지금 물건을 놓은 뒤 멈춥니다" if self.order_id is not None
                       else "⏸ 일시 정지 — 다음 주문은 첫 물건 전에 기다립니다")
        return True, "paused (지금 물건을 놓은 뒤 멈춤)"

    def resume(self):
        with self._cv:
            was = self.paused
            self.paused = False
            self._cv.notify_all()
        self.log.event("resume", "▶ 다시 시작")
        return True, "resumed" if was else "멈춰 있지 않았음"

    def handed_over(self):
        """사람이 물건을 받았다 — manual placer 가 기다리는 중이면 그것, 멈춘(stopped) 상태면 '빈손 확인' 으로 풀기"""
        fn = getattr(self.placer, "handed_over", None)
        if fn and fn():
            return True, "물건 받음"
        if self.holding and self.state == "stopped":
            self.holding, self.hold_reason, self.state = False, "", "idle"
            self.log.event("hold_cleared", "🙋 사람이 확인 — 빈손으로 보고 다음 주문을 받습니다")
            return True, "빈손 확인 — 다음 주문을 받음"
        return False, "기다리는 물건이 없음"

    # ------------------------------------------------------------ 주문
    def try_begin(self):
        """주문을 받을 수 있으면 None (잠금을 잡음 → run_order 가 풂), 아니면 거절 메시지"""
        if not self._busy.acquire(blocking=False):
            return "busy"
        if self.holding:
            self._busy.release()
            return json.dumps({"picked": {}, "skipped": [], "holding": True,
                               "reason": f"holding: 전 주문에서 멈춤 — 사람이 확인 후 handed_over ({self.hold_reason})"},
                              ensure_ascii=False)
        return None

    def submit(self, order_id, keywords):
        err = self.try_begin()
        if err:
            self.log.event("refused", f"주문 {order_id} 거절: {err[:80]}", order_id=order_id, reason=err)
            return False, err
        return self.run_order(order_id, keywords)

    def run_order(self, order_id, keywords):
        """try_begin 이 잡은 잠금을 끝에 풂 → (success, message JSON)"""
        t0 = time.monotonic()
        picked, skipped, reason = {}, [], ""
        try:
            items = []
            for k, kw in enumerate(keywords):
                pid = self.labels.to_pid(kw)
                items.append(Item(order_id, k + 1, len(keywords), kw, pid, self.labels.name(pid) if pid else kw,
                                  self.labels.instruction(kw)))
            self.order_id, self.done, self.total, self.current = order_id, 0, len(items), None
            self.state, self.step, self.hold_reason = "picking", None, ""
            self.log.event("order_start", f"🧾 주문 {order_id} 시작: {[it.keyword for it in items]}", order_id=order_id,
                           keywords=list(keywords), pids=[it.pid for it in items],
                           picker=type(self.picker).__name__, placer=type(self.placer).__name__)
            stopped = False
            if not items:
                reason = "키워드 없음"
                stopped = True
            else:
                try:
                    self.step = "start"
                    call_with_timeout(self.placer.start_order, self.prepare_timeout, order_id, items)
                except Exception as e:                       # noqa: BLE001 — 주문 시작 실패 (빈손)
                    _cancel(self.placer)
                    reason, stopped = f"주문 시작 실패 (placer.start_order): {e}", True
                    self.log.event("start_failed", f"🛑 {reason}", order_id=order_id, error=str(e))
            for it in items:
                if stopped:
                    skipped.append({"pid": it.pid, "keyword": it.keyword, "reason": "앞에서 멈춰 시도 안 함"})
                    continue
                self._checkpoint()
                kind, why = self._one(it)
                if kind == "picked":
                    picked[it.pid] = picked.get(it.pid, 0) + 1
                elif kind == "skipped":
                    skipped.append({"pid": it.pid, "keyword": it.keyword, "reason": why})
                else:
                    skipped.append({"pid": it.pid, "keyword": it.keyword, "reason": why})
                    reason, stopped = why, True
                self.done = it.index
                self._progress(it, f"{it.name} {'담음' if kind == 'picked' else '못 담음'} ({it.index}/{it.total})")
            if items and not stopped:
                self._checkpoint()
            empty = not self.holding
            if items:
                try:
                    self.step = "finish"
                    call_with_timeout(self.placer.finish_order, self.prepare_timeout, empty)
                except Exception as e:                       # noqa: BLE001 — 대답은 그대로
                    _cancel(self.placer)
                    self.log.event("finish_failed", f"⚠️ placer.finish_order 실패: {e}", order_id=order_id, error=str(e))
            if not reason and skipped:
                reason = "못 담은 물건 있음"
            success = not stopped and not skipped and bool(items)
            msg = {"picked": picked, "skipped": skipped, "reason": reason or "ok", "holding": self.holding}
            self.log.event("order_end", f"{'✅' if success else '⚠️'} 주문 {order_id} 끝 ({time.monotonic() - t0:.1f}초): "
                           f"담음 {picked}, 못 담음 {[s['keyword'] for s in skipped]}" + (f" — {reason}" if reason else ""),
                           order_id=order_id, success=success, seconds=round(time.monotonic() - t0, 2), **msg)
            return success, json.dumps(msg, ensure_ascii=False)
        finally:
            self.state = "stopped" if self.holding else "idle"
            self.step, self.current, self.order_id = None, None, None
            self._busy.release()

    # ------------------------------------------------------------ 물건 하나
    def _one(self, it):
        """→ ("picked" | "skipped" | "stopped", 이유)"""
        t0 = time.monotonic()
        self.current = it.pid
        if it.pid is None:
            return self._end(it, t0, "skipped", "키워드 표에 없음 (vision_labels.json)", 0)
        self._progress(it, f"{it.name} 담는 중 ({it.index}/{it.total})")

        self.step = "prepare"
        try:
            ok = call_with_timeout(self.placer.prepare, self.prepare_timeout, it)
        except StepTimeout as e:
            _cancel(self.placer)
            return self._hold(it, t0, f"놓을 자리 준비 시간 초과 ({e})", 0)
        except Exception as e:                               # noqa: BLE001
            return self._hold(it, t0, f"놓을 자리 준비 실패: {e}", 0)
        if not ok:
            return self._end(it, t0, "skipped", "봉투 자리 없음", 0)

        attempts = 0
        while True:
            attempts += 1
            self.step = "pick"
            try:
                res = call_with_timeout(self.picker.pick, self.pick_timeout, it)
            except StepTimeout as e:
                _cancel(self.picker)
                return self._hold(it, t0, f"잡기 시간 초과 ({e})", attempts)
            except Exception as e:                           # noqa: BLE001
                return self._hold(it, t0, f"잡기 결과 없음: {type(e).__name__}: {e}", attempts)
            if not isinstance(res, dict):
                return self._hold(it, t0, "잡기 결과 없음", attempts)
            self.log.event("pick_result", f"  잡기 {attempts}번째: {'성공' if res.get('ok') else '실패'}"
                           + ("" if res.get("ok") else f" ({res.get('stage')}, {res.get('error')})"),
                           order_id=it.order_id, pid=it.pid, attempt=attempts, result=res)
            if res.get("ok"):
                break
            if res.get("stage") == BEFORE and not res.get("grip_detected"):
                if attempts <= self.pick_retries:
                    self.log.info(f"  ↻ {it.name}: 잡기 전 단계 실패 — 한 번 더")
                    continue
                unprep = getattr(self.placer, "unprepare", None)
                if unprep:
                    unprep(it)
                return self._end(it, t0, "skipped", f"잡기 실패 {attempts}번: {res.get('error')}", attempts)
            why = "잡은 뒤 실패" if res.get("stage") == AFTER else "잡기 실패 (단계 모름)"
            if res.get("grip_detected"):
                why += ", 그리퍼가 물건을 쥠"
            return self._hold(it, t0, f"{why}: {res.get('error')}", attempts)

        self.holding, self.step = True, "place"
        self._progress(it, f"{it.name} 놓는 중 ({it.index}/{it.total})")
        try:
            pr = call_with_timeout(self.placer.place, self.place_timeout, it, res)
        except StepTimeout as e:
            _cancel(self.placer)
            return self._hold(it, t0, f"놓기 시간 초과 ({e})", attempts)
        except Exception as e:                               # noqa: BLE001
            return self._hold(it, t0, f"놓기 실패: {type(e).__name__}: {e}", attempts)
        if not (isinstance(pr, dict) and pr.get("ok")):
            return self._hold(it, t0, f"놓기 실패: {(pr or {}).get('error') if isinstance(pr, dict) else pr}", attempts)
        self.holding = False
        return self._end(it, t0, "picked", "", attempts)

    def _hold(self, it, t0, why, attempts):
        """들고 있을 수 있음 → 멈춤"""
        self.holding, self.hold_reason = True, why
        return self._end(it, t0, "stopped", why, attempts)

    def _end(self, it, t0, kind, why, attempts):
        mark = {"picked": "✅", "skipped": "⏭", "stopped": "🛑"}[kind]
        self.log.event("item", f"{mark} ({it.index}/{it.total}) {it.name} [{it.keyword}] {kind}"
                       + (f" — {why}" if why else "") + f" ({time.monotonic() - t0:.1f}초)",
                       order_id=it.order_id, index=it.index, keyword=it.keyword, pid=it.pid, result=kind, reason=why,
                       attempts=attempts, seconds=round(time.monotonic() - t0, 2))
        self.step = None
        return kind, why

    # ------------------------------------------------------------ 일시 정지 · 진행률
    def _checkpoint(self):
        """pause 면 resume 까지 기다림 — 물건을 놓은 뒤(빈손)에만 부름"""
        if not self.paused:
            return
        self.state = "paused"
        self.log.event("paused", "⏸ 멈춤 (빈손) — resume 을 기다립니다", order_id=self.order_id)
        self._progress(None, f"일시 정지 — {self.done}/{self.total} 담음, 다시 시작을 기다려요")
        with self._cv:
            while self.paused:
                self._cv.wait(0.5)
        self.state = "picking"
        self.log.event("resumed", "▶ 이어서 담습니다", order_id=self.order_id)

    def _progress(self, it, message):
        if not self.on_progress:
            return
        try:
            self.on_progress({"order_id": self.order_id, "current": it.pid if it else self.current, "done": self.done,
                              "total": self.total, "message": message, "paused": self.paused})
        except Exception as e:                               # noqa: BLE001 — 진행률 실패로 멈추지 않음
            self.log.info(f"⚠️ 진행률 보내기 실패: {e}")
