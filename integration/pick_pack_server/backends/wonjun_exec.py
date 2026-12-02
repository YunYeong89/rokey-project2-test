"""원준 잡기 (origin/package vision_project) — 물건마다 vision 컨테이너에서 `ros2 run vision_project pick` 을 한 번 실행

원준 pick 은 끝나도 종료하지 않음 (성공 → state picked, 실패 → state error 로 다음 명령을 기다리며 떠 있음).
그래서 결과는 종료 코드가 아니라 토픽 /detect_obj/detections (std_msgs/String JSON) 로 받고, 받으면 컨테이너 안 프로세스를 끈다.
  성공: {"state": "picked", "grip_detected": true, "robot_tcp_mm_zyz_deg": [...], "gripper_width_mm": ...}
  실패: {"state": "error", "error": "...", "state_at_failure": "fine" | "grasp_refine" | "picking" | ...}
끝난 자세: 물건을 쥔 채 10mm 들고 150mm 뺀 곳 (그리퍼 닫힘). 다음 pick 은 시작하자마자 HOME → SCAN 으로 움직이므로
반드시 놓은 뒤(빈손)에 다음 pick 을 실행 (runner 순서가 보장).

순서: ① 컨테이너에 남은 pick 정리 ② 시작 시각 기록 · 결과 기다리기 시작 ③ docker exec ... pick ④ 시작 뒤 온 picked/error
      ⑤ 컨테이너 안 pick 끄기 (docker exec 클라이언트를 죽여도 안쪽 프로세스는 남음 → pkill) ⑥ 결과
"""
import json
import os
import shlex
import subprocess
import threading
import time
from pathlib import Path

from runner import AFTER, BEFORE, UNKNOWN

PATTERN = "vision_project pick"
SOURCE = ("source /opt/ros/jazzy/setup.bash && source /opt/dsr_ws/install/setup.bash && "
          "source /ros2_ws/install/setup.bash")          # 비대화형 bash 는 .bashrc 를 안 읽으므로 직접 (docker/Dockerfile 과 같은 줄)
PASS_ENV = ("RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY", "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS", "CYCLONEDDS_URI")
# state_at_failure 가 이 값이면 잡기 동작(그리퍼 닫기)을 시작한 뒤 — 들고 있을 수 있음 (detection.py execute: state='picking' 부터)
GRASPING_STATES = {"picking", "picked"}


class WonjunExecPicker:
    def __init__(self, listen, container="vision", domain_id=None, extra_args=(), timeout=300.0, log=None,
                 log_dir=None, run=subprocess.run, popen=subprocess.Popen, clock=time.time, poll=0.2):
        """listen(callback): /detect_obj/detections 를 구독해 메시지 문자열마다 callback(str) 을 부르게 함 (ROS 층이 만듦)"""
        self.container, self.extra_args, self.timeout = container, list(extra_args), timeout
        self.domain_id = os.environ.get("ROS_DOMAIN_ID", "0") if domain_id is None else str(domain_id)
        self.log, self.run, self.popen, self.clock, self.poll = log, run, popen, clock, poll
        self.log_dir = Path(log_dir) if log_dir else None
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._cancel = threading.Event()
        self._waiting, self._since, self._result = False, 0.0, None
        listen(self._on_message)

    def _info(self, text):
        if self.log:
            self.log.info(text)

    # ------------------------------------------------------------ 토픽
    def _on_message(self, data):
        try:
            msg = json.loads(data)
        except (TypeError, ValueError):
            return
        if not isinstance(msg, dict) or msg.get("state") not in ("picked", "error"):
            return
        now = self.clock()
        with self._lock:
            if self._waiting and now >= self._since and self._result is None:
                self._result = msg
                self._event.set()

    # ------------------------------------------------------------ 명령
    def command(self, instruction):
        script = (f"{SOURCE} && exec ros2 run vision_project pick --normal --instruction {shlex.quote(instruction)} --headless"
                  + "".join(" " + shlex.quote(a) for a in self.extra_args))
        env = ["-e", f"ROS_DOMAIN_ID={self.domain_id}"]
        for k in PASS_ENV:
            if os.environ.get(k):
                env += ["-e", f"{k}={os.environ[k]}"]
        return ["docker", "exec", *env, self.container, "bash", "-c", script]

    def _kill(self, why):
        try:
            r = self.run(["docker", "exec", self.container, "pkill", "-f", PATTERN],
                         capture_output=True, text=True, timeout=15)
            self._info(f"  [wonjun] {why}: 컨테이너 안 pick 프로세스 " + ("끔" if r.returncode == 0 else "없음"))
            return r.returncode == 0
        except Exception as e:                       # noqa: BLE001
            self._info(f"  [wonjun] ⚠️ {why}: pkill 실패 ({e})")
            return False

    def cancel(self):
        self._cancel.set()

    def pick(self, item):
        self._cancel.clear()
        self._kill("시작 전 정리")                                         # ①
        with self._lock:                                                    # ②
            self._event.clear()
            self._result, self._since, self._waiting = None, self.clock(), True
        cmd = self.command(item.instruction)
        out = subprocess.DEVNULL
        log_path = None
        if self.log_dir:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            log_path = self.log_dir / f"wonjun_pick_{time.strftime('%Y%m%d_%H%M%S')}_{item.keyword}.log"
            out = open(log_path, "w", encoding="utf-8")
        self._info(f"  [wonjun] {item.label}: pick --instruction '{item.instruction}'" + (f" (출력: {log_path})" if log_path else ""))
        t0 = time.monotonic()
        proc, why = None, None
        try:
            proc = self.popen(cmd, stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)   # ③
            deadline = time.monotonic() + self.timeout
            while not self._event.wait(self.poll):                          # ④
                if self._cancel.is_set():
                    why = "취소됨 (시간 초과)"
                    break
                code = proc.poll()
                if code is not None:
                    self._event.wait(1.0)                                   # 끝나기 직전 메시지가 늦게 올 수 있음
                    if not self._event.is_set():
                        why = f"pick 프로세스가 결과 없이 끝남 (code {code})"
                    break
                if time.monotonic() > deadline:
                    why = f"{self.timeout:g}초 안에 결과 없음"
                    break
        finally:
            with self._lock:
                self._waiting = False
                msg = self._result
            self._kill("결과 받음" if msg else "끝냄")                      # ⑤
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(5)
                except Exception:                    # noqa: BLE001
                    proc.kill()
            if out is not subprocess.DEVNULL:
                out.close()
        return self.result(msg, why, time.monotonic() - t0, log_path)      # ⑥

    @staticmethod
    def result(msg, why=None, seconds=0.0, log_path=None):
        base = {"seconds": round(seconds, 2), "log": str(log_path) if log_path else None}
        if msg is None:
            return {**base, "ok": False, "stage": UNKNOWN, "grip_detected": False, "error": why or "결과 없음",
                    "state_at_failure": None}
        grip = bool(msg.get("grip_detected"))
        keep = {k: msg.get(k) for k in ("robot_tcp_mm_zyz_deg", "gripper_width_mm", "state_at_failure")}
        if msg.get("state") == "picked":
            return {**base, **keep, "ok": grip, "stage": AFTER, "grip_detected": grip,
                    "error": None if grip else "picked 인데 grip_detected=false"}
        saf = msg.get("state_at_failure")
        stage = UNKNOWN if not saf else (AFTER if saf in GRASPING_STATES else BEFORE)
        return {**base, **keep, "ok": False, "stage": stage, "grip_detected": grip, "error": msg.get("error") or "error"}
