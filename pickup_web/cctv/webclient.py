"""CCTV → 웹 HTTP (localhost). 웹이 꺼져 있거나 끊겨도 CCTV 는 계속 돌고, 다시 연결되면 지금 상태를 다시 보냄

  WebClient.post_event / upload / post_frame   보내기 (실패하면 False, 예외 없음)
  WebClient.listen(on_message, on_connect)     GET /api/cctv/stream (SSE) 를 받는 스레드. 끊기면 2초 뒤 다시
"""
import json
import queue
import threading
import time

import requests


class WebClient:
    def __init__(self, base, token, timeout=3.0):
        self.base = base.rstrip("/")
        self.s = requests.Session()
        self.s.headers["X-CCTV-Token"] = token
        self.timeout = timeout
        self.connected = False
        self._events = queue.Queue(maxsize=1000)
        self._frame_busy = threading.Lock()
        threading.Thread(target=self._sender, daemon=True, name="cctv-sender").start()

    # ------------------------------------------------------------ 보내기
    def post_event(self, kind, **kw):
        """순서대로 보냄 (별도 스레드). 큐가 가득 차면 버림 — 재연결 때 지금 상태를 다시 보냄"""
        try:
            self._events.put_nowait({"type": kind, **kw})
        except queue.Full:
            pass

    def _sender(self):
        while True:
            ev = self._events.get()
            for attempt in range(3):
                try:
                    r = self.s.post(f"{self.base}/api/cctv/event", json=ev, timeout=self.timeout)
                    if r.status_code in (401, 503):
                        print(f"[cctv] 웹이 이벤트를 거부: {r.status_code} {r.text[:120]}")
                    break
                except requests.RequestException:
                    time.sleep(0.5 * (attempt + 1))

    def get_state(self):
        r = self.s.get(f"{self.base}/api/cctv/state", timeout=self.timeout)
        r.raise_for_status()
        return r.json()

    def upload(self, alarm_id, kind, data):
        ctype = "video/mp4" if kind == "video" else "image/jpeg"
        for attempt in range(3):
            try:
                r = self.s.post(f"{self.base}/api/cctv/clip/{alarm_id}", params={"kind": kind}, data=data,
                                headers={"Content-Type": ctype}, timeout=30)
                if r.ok:
                    return True
                print(f"[cctv] 경보 {kind} 올리기 실패: {r.status_code} {r.text[:120]}")
                return False
            except requests.RequestException as e:
                print(f"[cctv] 경보 {kind} 올리기 재시도 ({e.__class__.__name__})")
                time.sleep(1 + attempt)
        return False

    def post_frame(self, jpeg):
        """실시간 화면 1장. 앞 장을 아직 보내는 중이면 이번 장은 건너뜀 (카메라 루프를 막지 않음)"""
        if not self._frame_busy.acquire(blocking=False):
            return

        def send():
            try:
                self.s.post(f"{self.base}/api/cctv/frame", data=jpeg, headers={"Content-Type": "image/jpeg"},
                            timeout=self.timeout)
            except requests.RequestException:
                pass
            finally:
                self._frame_busy.release()
        threading.Thread(target=send, daemon=True).start()

    # ------------------------------------------------------------ 받기 (SSE)
    def listen(self, on_message, on_connect=None, on_disconnect=None):
        def run():
            warned = False
            while True:
                try:
                    with self.s.get(f"{self.base}/api/cctv/stream", stream=True, timeout=(3, 15)) as r:
                        if r.status_code in (401, 503):
                            if not warned:
                                print(f"[cctv] 웹이 연결을 거부: {r.status_code} {r.text[:200]}")
                                warned = True
                            time.sleep(5)
                            continue
                        r.raise_for_status()
                        self.connected, warned = True, False
                        print(f"[cctv] 웹 연결됨: {self.base}")
                        if on_connect:
                            on_connect()
                        kind, data = None, []
                        for line in r.iter_lines(decode_unicode=True):
                            if line is None:
                                continue
                            if line == "":
                                if kind and data:
                                    try:
                                        on_message(kind, json.loads("\n".join(data)))
                                    except Exception as e:
                                        print(f"[cctv] 이벤트 처리 실패 {kind}: {e}")
                                kind, data = None, []
                            elif line.startswith("event:"):
                                kind = line[6:].strip()
                            elif line.startswith("data:"):
                                data.append(line[5:].strip())
                except requests.RequestException as e:
                    if self.connected or not warned:
                        print(f"[cctv] 웹 연결 안 됨 ({e.__class__.__name__}) — 2초마다 다시 시도")
                        warned = True
                if self.connected:
                    self.connected = False
                    if on_disconnect:
                        on_disconnect()
                time.sleep(2)
        threading.Thread(target=run, daemon=True, name="cctv-sse").start()
