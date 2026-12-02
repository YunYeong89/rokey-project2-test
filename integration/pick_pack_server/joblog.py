"""작업 기록 — 콘솔 + runtime/pick_pack_log.jsonl (한 줄에 사건 하나). runtime/ 은 git 제외

  log = JobLog()                  # PICK_PACK_RUNTIME_DIR 이 있으면 그 폴더
  log.event("order_start", order_id=3, keywords=[...])
  log.info("사람이 읽는 줄")       # 콘솔에만
"""
import json
import os
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUNTIME = Path(os.environ.get("PICK_PACK_RUNTIME_DIR", HERE / "runtime"))


class JobLog:
    def __init__(self, path=None, echo=lambda s: print(s, flush=True)):
        self.path = Path(path) if path else RUNTIME / "pick_pack_log.jsonl"
        self.echo = echo
        self.lock = threading.Lock()

    def info(self, text):
        if self.echo:
            self.echo(f"[pick_pack] {text}")

    def event(self, kind, text=None, **fields):
        rec = {"t": round(time.time(), 3), "at": time.strftime("%Y-%m-%d %H:%M:%S"), "event": kind, **fields}
        if text:
            self.info(text)
        try:
            with self.lock:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                with open(self.path, "a", encoding="utf-8") as f:
                    f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
        except OSError as e:                      # 기록 실패로 작업을 멈추지 않음
            self.info(f"⚠️ 기록 실패 ({self.path}): {e}")
