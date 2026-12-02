#!/usr/bin/env python3
"""잡기 · 놓기 연결 노드 — 웹의 /pick_keywords_srv 를 받아 물건마다 잡기 → 놓기, 끝나면 대답 (ROS 층만, 반복은 runner.py)

  source /opt/ros/jazzy/setup.bash && source ros_pkgs/install/setup.bash
  python3 pick_pack_server.py                                   # 가짜 잡기 · 가짜 놓기 (기본, 로봇 안 움직임)
  python3 pick_pack_server.py --placer manual                   # 가짜 잡기 + 사람이 받기 (Enter / handed_over)
  python3 pick_pack_server.py --picker wonjun_exec --placer manual --real     # 진짜 로봇 (확인 입력)
  python3 pick_pack_server.py --picker wonjun_exec --placer sejin --real

받음  /pick_keywords_srv (rokey_interfaces/srv/PickKeywords)  하나라도 못 담으면 success=False, message JSON
      /pick_pack/pause · /pick_pack/resume · /pick_pack/handed_over (std_srvs/srv/Trigger)  바로 대답
      /detect_obj/detections (std_msgs/String)  원준 pick 결과 (--picker wonjun_exec 일 때만)
보냄  /order_status (std_msgs/String)  state "picking" 만 — done/error 는 서비스 대답으로만 (웹이 주문을 두 번 끝내지 않게)
      /robot_status (std_msgs/String, 1초마다)  {"state", "order_id", "done", "total", "current", "paused", "holding", ...}
README.md 참고
"""
import argparse
import json
import os
import queue
import sys
import threading
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from backends import PICKERS, PLACERS, REAL  # noqa: E402
from joblog import RUNTIME, JobLog  # noqa: E402
from labels import PICKPLACE_DIR, Labels  # noqa: E402
from runner import AFTER, BEFORE, Runner  # noqa: E402


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="웹 키워드 → 잡기 · 놓기 연결 노드")
    ap.add_argument("--picker", choices=PICKERS, default="fake")
    ap.add_argument("--placer", choices=PLACERS, default="fake")
    ap.add_argument("--real", action="store_true", help="진짜 로봇 부품(wonjun_exec · sejin)을 켜도 됨 — 시작 전에 확인 입력")
    ap.add_argument("--service", default="/pick_keywords_srv")
    ap.add_argument("--pick-timeout", type=float, default=None, help="잡기 한 번 시간 제한(초) — 기본 fake 30, wonjun 300")
    ap.add_argument("--place-timeout", type=float, default=180.0, help="놓기 시간 제한(초)")
    ap.add_argument("--prepare-timeout", type=float, default=120.0, help="자리 준비 · 주문 시작 · 끝 시간 제한(초)")
    ap.add_argument("--pick-retries", type=int, default=1, help="잡기 전 단계 실패를 몇 번 더 시도할지")
    ap.add_argument("--fake-pick-sec", type=float, default=2.0)
    ap.add_argument("--fake-fail-rate", type=float, default=0.0)
    ap.add_argument("--fake-fail-stage", choices=(BEFORE, AFTER), default=BEFORE)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--handover-timeout", type=float, default=120.0, help="manual: 사람이 받을 때까지(초)")
    ap.add_argument("--container", default="vision", help="wonjun_exec: 원준 docker 컨테이너 이름")
    ap.add_argument("--wonjun-arg", action="append", default=[], help="wonjun_exec: pick 에 더 줄 인자 (여러 번)")
    ap.add_argument("--sejin-gripper", choices=("ros", "modbus"), default="ros", help="sejin: 그리퍼 연결 (robot_server 기본 ros)")
    ap.add_argument("--sejin-detector", default=None, help="sejin: 봉투 인식기 (기본 세진 config.DETECTOR)")
    ap.add_argument("--shelf-z", type=float, default=None, help="sejin: 선반 면 높이 mm (held_grasp_h 계산, 없으면 fixed_shelf.json)")
    args = ap.parse_args(argv)
    if args.pick_timeout is None:
        args.pick_timeout = 300.0 if args.picker == "wonjun_exec" else 30.0
    if args.placer == "manual":
        args.place_timeout = max(args.place_timeout, args.handover_timeout + 10.0)   # 사람 기다림이 먼저 끝나게
    return args


def check_real(args, ask=input):
    """진짜 부품이면 --real + 확인 입력이 있어야 → True. 아니면 이유를 출력하고 False"""
    real = sorted({args.picker, args.placer} & REAL)
    if not real:
        return True
    if not args.real:
        print(f"[pick_pack] ❌ {', '.join(real)} 는 실제 로봇을 움직입니다. --real 을 같이 줘야 켜집니다.", flush=True)
        return False
    print(f"\n⚠️  실제 로봇이 움직입니다 ({', '.join(real)}). 주변에 사람이 없고 비상 정지 버튼이 손에 닿는지 확인하세요.\n"
          "   robot_server(세진)는 꺼져 있어야 합니다.", flush=True)
    try:
        answer = ask("   계속하려면 yes 입력: ")
    except EOFError:
        answer = ""
    if answer.strip().lower() != "yes":
        print("[pick_pack] 취소", flush=True)
        return False
    return True


def make_backends(args, log, listen):
    if args.picker == "wonjun_exec":
        from backends.wonjun_exec import WonjunExecPicker
        picker = WonjunExecPicker(listen, container=args.container, extra_args=args.wonjun_arg,
                                  timeout=args.pick_timeout, log=log, log_dir=RUNTIME / "wonjun_logs")
    else:
        from backends.fake import FakePicker
        picker = FakePicker(args.fake_pick_sec, args.fake_fail_rate, args.fake_fail_stage, seed=args.seed)
    if args.placer == "sejin":
        from backends.sejin import SejinPlacer
        placer = SejinPlacer(PICKPLACE_DIR, gripper=args.sejin_gripper, detector=args.sejin_detector,
                             shelf_z=args.shelf_z, log=log)
    elif args.placer == "manual":
        from backends.manual import ManualPlacer
        placer = ManualPlacer(timeout=args.handover_timeout, log=log)
    else:
        from backends.fake import FakePlacer
        placer = FakePlacer()
    return picker, placer


class PickPackServer:
    def __init__(self, args, log):
        import rclpy
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
        from rclpy.node import Node
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        try:
            from rokey_interfaces.srv import PickKeywords
        except ImportError as e:
            raise SystemExit(f"rokey_interfaces 를 못 불러옴 ({e}) — 저장소 ros_pkgs 를 colcon build 하고 "
                             "source ros_pkgs/install/setup.bash") from e
        self.rclpy, self.String, self.log = rclpy, String, log
        self.node = Node("pick_pack_server")
        order_group = ReentrantCallbackGroup()            # 처리 중 새 주문도 콜백이 돌아 바로 busy 로 대답
        control_group = ReentrantCallbackGroup()          # 주문이 오래 걸려도 pause · resume · handed_over · 상태 발행
        topic_group = MutuallyExclusiveCallbackGroup()    # 원준 결과 토픽
        self.pub_order = self.node.create_publisher(String, "/order_status", 10)
        self.pub_robot = self.node.create_publisher(String, "/robot_status", 10)

        def listen(callback):
            self.node.create_subscription(String, "/detect_obj/detections", lambda m: callback(m.data), 10,
                                          callback_group=topic_group)
        picker, placer = make_backends(args, log, listen)
        self.runner = Runner(picker, placer, Labels(), log, pick_timeout=args.pick_timeout,
                             place_timeout=args.place_timeout, prepare_timeout=args.prepare_timeout,
                             pick_retries=args.pick_retries, on_progress=self.on_progress)
        self.picker = picker
        self.answered = set()                              # 대답을 보낸 주문 — 그 뒤로 /order_status 를 보내지 않음
        self.lock = threading.Lock()
        self.jobs = queue.Queue()
        self.pending = []                                  # 대답을 기다리는 주문 (끌 때 풀어 줌)
        threading.Thread(target=self.worker, daemon=True, name="pick-pack-loop").start()

        self.node.create_service(PickKeywords, args.service, self.on_order, callback_group=order_group)
        for name, fn in (("pause", self.runner.pause), ("resume", self.runner.resume),
                         ("handed_over", self.runner.handed_over)):
            self.node.create_service(Trigger, f"/pick_pack/{name}", self._trigger(fn), callback_group=control_group)
        self.node.create_timer(1.0, self.publish_robot_status, callback_group=control_group)
        log.event("server_start", f"준비: {args.service} (picker={args.picker}, placer={args.placer}, "
                  f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}, 잡기 {args.pick_timeout:g}초 · "
                  f"놓기 {args.place_timeout:g}초 제한)", picker=args.picker, placer=args.placer, real=args.real)

    def _pub(self, pub, data):
        pub.publish(self.String(data=json.dumps(data, ensure_ascii=False)))

    def _trigger(self, fn):
        def cb(_req, res):
            ok, msg = fn()
            res.success, res.message = bool(ok), str(msg)
            return res
        return cb

    # ------------------------------------------------------------ 주문 (서비스 콜백 → 반복 스레드 → 대답)
    def on_order(self, req, res):
        oid, keywords = int(req.order_id), [str(k) for k in req.keywords]
        err = self.runner.try_begin()
        if err:
            self.log.event("refused", f"주문 {oid} 거절: {err[:80]}", order_id=oid, reason=err)
            res.success, res.message = False, err
            return res
        with self.lock:
            self.answered.discard(oid)
        job = {"order_id": oid, "keywords": keywords, "done": threading.Event(), "result": (False, "내부 오류")}
        with self.lock:
            self.pending.append(job)
        self.jobs.put(job)
        job["done"].wait()
        with self.lock:
            self.pending.remove(job)
        res.success, res.message = job["result"]
        return res

    def worker(self):
        while True:
            job = self.jobs.get()
            try:
                job["result"] = self.runner.run_order(job["order_id"], job["keywords"])
            except Exception as e:                           # noqa: BLE001 — 대답은 꼭 보냄
                self.log.event("crash", f"❌ 반복 중 오류: {e}", order_id=job["order_id"], error=repr(e))
                job["result"] = (False, json.dumps({"picked": {}, "skipped": [], "reason": f"내부 오류: {e}",
                                                    "holding": True}, ensure_ascii=False))
            with self.lock:
                self.answered.add(job["order_id"])
            job["done"].set()

    def on_progress(self, p):
        with self.lock:
            if p["order_id"] is None or p["order_id"] in self.answered:
                return
            self._pub(self.pub_order, {"order_id": p["order_id"], "state": "picking", "current": p["current"],
                                       "done": p["done"], "total": p["total"], "message": p["message"]})

    def publish_robot_status(self):
        self._pub(self.pub_robot, self.runner.status())

    def spin(self):
        from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
        ex = MultiThreadedExecutor(num_threads=6)
        ex.add_node(self.node)
        try:
            ex.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            self.stop(ex)

    def stop(self, ex):
        """끄기 (Ctrl+C · SIGTERM): 기다리던 주문 콜백에 실패로 대답해 풀어 줌 — 안 그러면 executor 스레드가 끝나지 않음"""
        st = self.runner.status()
        if st["order_id"] is not None or st["holding"]:
            self.log.event("server_stop", f"⚠️ 주문 처리 중에 끔 — 로봇 상태를 사람이 확인하세요 ({st})", status=st)
        for part in (self.picker, self.runner.placer):
            cancel = getattr(part, "cancel", None)
            if cancel:
                try:
                    cancel()
                except Exception:                            # noqa: BLE001
                    pass
        with self.lock:
            for job in self.pending:
                job["result"] = (False, json.dumps({"picked": {}, "skipped": [], "holding": True,
                                                    "reason": "pick_pack_server 가 꺼짐 — 사람이 확인"}, ensure_ascii=False))
                job["done"].set()
        ex.shutdown(timeout_sec=3.0)
        self.node.destroy_node()


def main(argv=None):
    args = parse_args(argv)
    if not check_real(args):
        return 2
    import rclpy
    rclpy.init()
    log = JobLog()
    try:
        PickPackServer(args, log).spin()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
