"""픽업대 CCTV (웹과 별도 프로세스, 같은 PC 의 웹과 localhost HTTP. ROS 안 씀)

    cd pickup_web
    cctv/.venv/bin/python -m cctv.cctv_node                    # 맥북 내장 카메라 0, 웹 http://127.0.0.1:8000
    cctv/.venv/bin/python -m cctv.cctv_node --camera 1 --show  # USB 웹캠 + 이 PC 에 확인 창
    cctv/.venv/bin/python -m cctv.cctv_node --video 시험.mp4    # 카메라 대신 영상 파일 (시험용)

하는 일 (판단은 웹이 함 — 여기는 사실만 보냄)
  - 사람: MediaPipe Pose (CPU), --pose-every 프레임마다 한 번 → person_in / person_out
  - 칸: roi.json 의 칸마다 빈 칸 기준 사진과 비교 (모델 없음). 관절이 칸에 겹치면 보류, 비켜난 뒤 1.5초 같아야 slot_filled / slot_empty
  - 최근 프레임은 메모리 링 버퍼에만. 웹이 alarm 을 보내면 [빈 시각 - 7초, + 3초] 를 H.264 mp4 + 사진으로 올림
  - 관리자가 CCTV 탭을 볼 때만 관절 · 칸(초록 = 있음, 빨강 = 비었음)을 그린 화면을 보냄 (녹화 안 함)
  - 웹이 꺼져 있어도 계속 돌고, 다시 연결되면 지금 칸 상태를 다시 보냄
"""
import argparse
import sys
import threading
import time

from .clipper import RingBuffer, encode_mp4, find_ffmpeg
from .common import BASE_FILE, CAMERA_HELP, MODEL_FILE, ROI_FILE, load_roi, open_camera, read_token
from .slots import SlotJudge

GREEN, RED, GRAY, YELLOW = (60, 200, 60), (40, 40, 230), (160, 160, 160), (0, 210, 255)


class Node:
    def __init__(self, args):
        import cv2
        self.cv2 = cv2
        self.args = args
        self.size = (args.width, args.height)
        token = read_token()
        if not token:
            sys.exit("[cctv] 토큰이 없어요. pickup_web 에서 한 번만:\n"
                     "  python3 -c \"import secrets; print('PICKUP_CCTV_TOKEN=' + secrets.token_urlsafe(24))\" >> .env\n"
                     "  (웹도 같은 .env 를 읽음 — 만든 뒤 웹을 다시 켜기)")
        try:
            cfg = load_roi()
        except FileNotFoundError:
            sys.exit(f"[cctv] 칸 설정이 없어요 ({ROI_FILE}). 먼저: cctv/.venv/bin/python -m cctv.setup_roi")
        base = cv2.imread(str(BASE_FILE))
        if base is None:
            sys.exit(f"[cctv] 빈 칸 기준 사진이 없어요 ({BASE_FILE}). 다시: cctv/.venv/bin/python -m cctv.setup_roi")
        if (base.shape[1], base.shape[0]) != self.size:
            base = cv2.resize(base, self.size)
        self.judge = SlotJudge(cfg, base)
        self.pose = None
        if not args.no_pose:
            from .pose import PoseDetector
            self.pose = PoseDetector(args.model)
        self.ring = RingBuffer(args.buffer_sec)
        from .webclient import WebClient
        self.web = WebClient(args.web, token)
        self.lock = threading.Lock()
        self.live = False
        self.ledger = {}                 # 칸 → {"code", "authorized_until", "expired"} (화면 표시용)
        self.alarms = []                 # 영상을 만들 경보
        self.persons, self.person, self.last_person = [], False, 0.0
        if not find_ffmpeg():
            print("[cctv] ⚠ ffmpeg 가 없어요 — 경보 때 사진만 올려요 (brew install ffmpeg)")

    # ------------------------------------------------------------ 웹 → CCTV
    def on_message(self, kind, d):
        with self.lock:
            if kind == "state":
                self.ledger = {s["slot"]: s for s in d.get("slots", [])}
                self.live = bool(d.get("live"))
            elif kind in ("ready", "authorized", "expired"):
                cur = self.ledger.setdefault(d["slot"], {"slot": d["slot"]})
                cur.update(order_id=d.get("order_id"), code=d.get("code"))
                if kind == "authorized":
                    cur["authorized_until"] = d.get("until")
                if kind == "expired":
                    cur["expired"] = True
            elif kind in ("picked_up", "released"):
                self.ledger[d["slot"]] = {"slot": d["slot"], "order_id": None, "code": None}
            elif kind == "alarm":
                self.alarms.append(d)
            elif kind == "live":
                self.live = bool(d.get("on"))
        if kind not in ("state", "live"):
            print(f"[cctv] 웹: {kind} {d.get('slot', '')}번 칸 {d.get('code') or ''}")

    def on_connect(self):
        """웹에 다시 붙음 → 지금 사람 · 칸 상태를 다시 보냄"""
        now = time.time()
        self.web.post_event("person_in" if self.person else "person_out", t=now)
        for n, w in self.judge.watchers.items():
            kind = w.resend()
            if kind:
                self.web.post_event(kind, slot=n, t=now)

    # ------------------------------------------------------------ 경보 영상
    def make_clip(self, a):
        aid, t0 = a["alarm_id"], a["empty_at"]
        pre, post = a.get("pre_sec", 7), a.get("post_sec", 3)
        photo = self.ring.nearest(t0 - 1.0)            # 가져가는 순간 근처 한 장
        if photo:
            self.web.upload(aid, "photo", photo)
        frames = self.ring.segment(t0 - pre, t0 + post)
        try:
            mp4 = encode_mp4(frames)
            ok = self.web.upload(aid, "video", mp4)
            print(f"[cctv] 경보 영상 {aid}: {len(frames)}장, {len(mp4) // 1024} KB {'올림' if ok else '올리기 실패'}")
        except Exception as e:
            print(f"[cctv] 경보 영상 {aid} 만들기 실패: {e}")

    def due_alarms(self, now):
        with self.lock:
            due = [a for a in self.alarms if now >= a["empty_at"] + a.get("post_sec", 3) + 0.3]
            self.alarms = [a for a in self.alarms if a not in due]
        for a in due:
            threading.Thread(target=self.make_clip, args=(a,), daemon=True).start()

    # ------------------------------------------------------------ 화면 (관리자 실시간 · --show)
    def draw(self, frame, now):
        cv2 = self.cv2
        img = frame.copy()
        for joints in self.persons:
            from .pose import SKELETON
            for a, b in SKELETON:
                pa, pb = joints[a], joints[b]
                if pa[2] > .3 and pb[2] > .3:
                    cv2.line(img, (int(pa[0]), int(pa[1])), (int(pb[0]), int(pb[1])), YELLOW, 2)
            for i in (11, 12, 15, 16, 23, 24):
                x, y, v = joints[i]
                if v > .3:
                    cv2.circle(img, (int(x), int(y)), 5, (255, 255, 255), -1)
        with self.lock:
            ledger = dict(self.ledger)
        for n, w in self.judge.watchers.items():
            x, y, ww, hh = self.judge.rects[n]
            color = GRAY if w.reported is None else GREEN if w.reported else RED
            cv2.rectangle(img, (x, y), (x + ww, y + hh), color, 3)
            state = "WAIT" if w.blocked else ("?" if w.reported is None else "FILLED" if w.reported else "EMPTY")
            cv2.putText(img, f"{n} {state} {int(w.ratio * 100)}%", (x + 4, y + 22), cv2.FONT_HERSHEY_SIMPLEX, .6, color, 2)
            code = (ledger.get(n) or {}).get("code")
            if code:
                cv2.putText(img, code, (x + 4, y + hh - 8), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2)
        stamp = time.strftime("%H:%M:%S", time.localtime(now))
        cv2.putText(img, f"{stamp}  person {len(self.persons)}  {'WEB' if self.web.connected else 'NO WEB'}",
                    (10, self.size[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 2)
        return img

    # ------------------------------------------------------------ 메인 루프
    def open_source(self):
        if self.args.video:
            cap = self.cv2.VideoCapture(self.args.video)
            return cap if cap.isOpened() else None
        return open_camera(self.args.camera, *self.size)

    def run(self):
        cv2, args = self.cv2, self.args
        cap = self.open_source()
        if cap is None:
            sys.exit(f"[cctv] 영상 파일을 못 열었어요: {args.video}" if args.video else CAMERA_HELP.format(camera=args.camera))
        self.web.listen(self.on_message, on_connect=self.on_connect)
        period = 1.0 / args.fps
        i, last_hb, last_live, last_stat, n_stat, pose_ms = 0, 0.0, 0.0, time.time(), 0, 0.0
        print(f"[cctv] 시작: {'영상 ' + args.video if args.video else '카메라 ' + str(args.camera)} · {args.fps} fps · "
              f"사람 감지 {'끔' if self.pose is None else f'{args.pose_every}프레임마다'} · 웹 {args.web}")
        try:
            while True:
                t_start = time.time()
                ok, frame = cap.read()
                if not ok or frame is None:
                    if args.video and args.loop:
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        continue
                    if args.video:
                        print("[cctv] 영상 끝")
                        time.sleep(args.linger)
                        break
                    print("[cctv] 카메라 프레임 없음 — 다시 여는 중")
                    cap.release()
                    time.sleep(1)
                    cap = self.open_source() or cap
                    continue
                if (frame.shape[1], frame.shape[0]) != self.size:
                    frame = cv2.resize(frame, self.size)
                now = time.time()
                ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if ok:
                    self.ring.add(now, jpg.tobytes())
                i += 1
                if self.pose is not None and i % args.pose_every == 0:
                    t0 = time.time()
                    self.persons = self.pose.detect(frame, now)
                    pose_ms = (time.time() - t0) * 1000
                if self.persons:
                    self.last_person = now
                    if not self.person:
                        self.person = True
                        self.web.post_event("person_in", t=now)
                elif self.person and now - self.last_person > 2.0:
                    self.person = False
                    self.web.post_event("person_out", t=now)
                for kind, n, t in self.judge.step(frame, self.persons, now):
                    print(f"[cctv] {n}번 칸 {'있음' if kind == 'slot_filled' else '비었음'}")
                    self.web.post_event(kind, slot=n, t=t)
                if now - last_hb >= 2.0:
                    last_hb = now
                    self.web.post_event("heartbeat", person=self.person, t=now)
                self.due_alarms(now)
                if (self.live or args.show) and now - last_live >= 1.0 / args.live_fps:
                    last_live = now
                    view = self.draw(frame, now)
                    if self.live:
                        ok, vj = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])
                        if ok:
                            self.web.post_frame(vj.tobytes())
                    if args.show:
                        cv2.imshow("pickup CCTV (q: quit)", view)
                if args.show and cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                n_stat += 1
                if now - last_stat >= 30:
                    print(f"[cctv] {n_stat / (now - last_stat):.1f} fps · 사람 감지 {pose_ms:.0f} ms · "
                          f"칸 {[('?' if w.reported is None else int(w.reported)) for w in self.judge.watchers.values()]}")
                    last_stat, n_stat = now, 0
                rest = period - (time.time() - t_start)
                if rest > 0:
                    time.sleep(rest)
        except KeyboardInterrupt:
            pass
        finally:
            cap.release()
            if self.pose is not None:
                self.pose.close()
            if args.show:
                cv2.destroyAllWindows()
            print("[cctv] 끝")


def main():
    ap = argparse.ArgumentParser(description="픽업대 CCTV (사실만 웹에 보냄, 판단은 웹)")
    ap.add_argument("--camera", type=int, default=0, help="카메라 번호 (맥북 내장 0, USB 웹캠 1 · 2)")
    ap.add_argument("--video", help="카메라 대신 영상 파일 (시험용)")
    ap.add_argument("--loop", action="store_true", help="--video 를 반복")
    ap.add_argument("--linger", type=float, default=0.0, help="--video 가 끝난 뒤 이만큼 기다렸다가 끝냄 (경보 영상 올리기)")
    ap.add_argument("--web", default="http://127.0.0.1:8000", help="웹 주소 (같은 PC)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=float, default=10, help="처리 fps (경보 영상도 이 정도)")
    ap.add_argument("--pose-every", type=int, default=3, help="사람 감지를 몇 프레임마다 (2~3)")
    ap.add_argument("--no-pose", action="store_true", help="사람 감지 끔 (가림 판단도 없음 — 시험용)")
    ap.add_argument("--model", default=str(MODEL_FILE), help="pose_landmarker_lite.task 경로")
    ap.add_argument("--buffer-sec", type=float, default=25, help="메모리 링 버퍼 길이 (경보 전 7초 + 의심 10초 + 여유)")
    ap.add_argument("--live-fps", type=float, default=8, help="관리자 실시간 화면 fps (5~10)")
    ap.add_argument("--show", action="store_true", help="이 PC 에 확인 창 띄우기")
    Node(ap.parse_args()).run()


if __name__ == "__main__":
    main()
