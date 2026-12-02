#!/usr/bin/env python3
"""봉투 촬영 자세에서 컬러 · 깊이 · 내부값 · TCP 자세를 npz 로 저장 (나중에 plan_basket_offline.py 로 재생)

기본: 지금 자세에서 촬영만 — 팔을 움직이지 않음 (ROS_DOMAIN_ID=70 실물 로봇에서도 허용)
      움직이는 함수(movej)는 RobotIO(allow_motion=True) 일 때만 열리고, 그건 --move 경로에서만 만든다.
--move: BASKET_VIEW_POSE 로 저속 movej 한 번 (y/N 확인) → 정지 후 촬영. ROS_DOMAIN_ID=73 에서만.
        positions.json 에 봉투 촬영 자세가 없으면(세진 예시값) 거부.
        가상 로봇(sodvir)으로 예시값 자세를 시험할 때만 --allow-example-pose (73 전용, 경고 표시)
--fake-camera [npz]: 카메라 대신 합성 장면(로봇에서 읽은 TCP 자세에서 본 모습) 또는 npz 를 같은 /camera 토픽으로 발행. 73 전용.
그리퍼 동작 없음, home() 없음 (세진 DoosanArm 을 만들지 않고 DSR_ROBOT2 의 읽기 함수 · movej 만 씀).

  export ROS_DOMAIN_ID=73
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  python3 capture_basket.py --show-pose                           # 로봇 없이: BASKET_VIEW_POSE 의 TCP · 카메라 방향 계산
  python3 capture_basket.py --fake-camera                         # 가상 로봇 지금 자세 + 가짜 카메라
  python3 capture_basket.py --fake-camera --move --allow-example-pose   # 가상 로봇을 예시 자세로 (저속, y/N)
"""
import argparse
import sys
import time

import common

POSX_SRV = "dsr_controller2/aux_control/get_current_posx"     # DSR_ROBOT2 와 같은 이름 (노드 이름공간 dsr01 아래)


class RobotIO:
    """두산 로봇 — 읽기(TCP · 관절)는 늘, 움직이기는 allow_motion=True 일 때만. 그리퍼 · home 은 아예 없음"""

    def __init__(self, allow_motion=False, wait=5.0):
        import rclpy
        config = common.sejin_config()
        try:
            import DR_init
            from dsr_msgs2.srv import GetCurrentPosx
        except ImportError as e:
            sys.exit(f"❌ 두산 패키지를 못 불러옴 ({e}) — 먼저 `sod` (source ~/cobot1_ws/ws_cobot_pjt/ws_dsr/install/setup.bash)")
        from robot.robot_arm import _setup_dr_init          # 세진 함수 그대로 (DR_init 에 로봇 id · 모델 · 노드 지정)
        if not rclpy.ok():
            rclpy.init()
        self.allow_motion = bool(allow_motion)
        self.node = rclpy.create_node("basket_capture", namespace=config.ROBOT_ID)
        probe = self.node.create_client(GetCurrentPosx, POSX_SRV)
        if not probe.wait_for_service(timeout_sec=wait):          # 없으면 DSR_ROBOT2 가 무한히 기다리므로 먼저 확인
            sys.exit(f"❌ 로봇 서비스 /{config.ROBOT_ID}/{POSX_SRV} 가 {wait:g}초 안에 안 보임 — bringup(sodvir/roboton) · "
                     f"ROS_DOMAIN_ID={common.domain()} 확인")
        self.node.destroy_client(probe)
        _setup_dr_init(DR_init, self.node)
        import DSR_ROBOT2 as dr
        self._dr = dr

    def read(self):
        posx = [float(v) for v in self._dr.get_current_posx()[0]]
        posj = [float(v) for v in self._dr.get_current_posj()]
        return posx, posj

    def movej_slow(self, joints, vel, acc):
        if not self.allow_motion:                                 # 촬영만 모드에서는 절대 움직이지 않음
            raise RuntimeError("움직이지 않는 모드입니다 (--move 가 아님)")
        ret = self._dr.movej([float(v) for v in joints], vel=vel, acc=acc)
        self._dr.mwait()
        return ret


def ask(prompt, answer=input):
    try:
        return answer(prompt).strip().lower() in ("y", "yes")
    except EOFError:
        return False


def banner(lines):
    w = max(len(s) for s in lines) + 4
    print("\n" + "!" * w)
    for s in lines:
        print(f"! {s}")
    print("!" * w + "\n", flush=True)


def check_args(args, pos):
    """도메인 · 자세 규칙 → 거부면 sys.exit"""
    if args.allow_example_pose and not args.move:
        sys.exit("❌ --allow-example-pose 는 --move 와 같이만 씁니다")
    if args.move:
        common.require_test_domain("--move")
    if args.fake_camera is not None:
        common.require_test_domain("--fake-camera")
    if args.move and not pos["basket_view_taught"]:
        banner(["⚠️  positions.json 에 '봉투 촬영 자세' 가 없습니다 — BASKET_VIEW_POSE 는 세진 예시값(계산값)입니다.",
                "   티칭하지 않은 자세로 팔을 움직이면 탁자 · 매대 · 사람과 부딪힐 수 있습니다.",
                "   positions.json 을 받아 --positions 경로 로 주세요 (세진 폴더에 복사하지 않아도 됨)."])
        if not args.allow_example_pose:
            sys.exit("❌ --move 거부 (예시값 자세). 가상 로봇(sodvir) 시험만 --allow-example-pose")
        print("   --allow-example-pose: ROS_DOMAIN_ID=73 가상 로봇 시험으로 보고 계속합니다 (실물 로봇에는 쓰지 마세요)\n")


def main(argv=None, answer=input):
    ap = argparse.ArgumentParser(description="봉투 촬영 자세 캡처 → npz (기본: 움직이지 않음)")
    ap.add_argument("--move", action="store_true", help="BASKET_VIEW_POSE 로 저속 movej 한 번 (73 전용, y/N 확인)")
    ap.add_argument("--allow-example-pose", action="store_true", help="positions.json 없이 예시값 자세로 --move (가상 로봇 시험)")
    ap.add_argument("--positions", help="positions.json 경로 (세진 폴더에 복사하지 않음)")
    ap.add_argument("--fake-camera", nargs="?", const="synth", default=None, metavar="NPZ",
                    help="가짜 카메라 토픽 (값 없으면 합성 장면, 경로면 그 npz) — 73 전용")
    ap.add_argument("--vel", type=float, default=10.0, help="--move 관절 속도 deg/s (기본 10, 세진 평소 30)")
    ap.add_argument("--acc", type=float, default=10.0, help="--move 관절 가속도 deg/s² (기본 10)")
    ap.add_argument("--shots", type=int, default=None, help="찍을 장수 (기본 세진 BAG_SHOTS)")
    ap.add_argument("--out", help="저장할 npz 경로 (기본 out/<시각>_capture/capture.npz)")
    ap.add_argument("--tcp-length", type=float, default=None,
                    help=f"플랜지~TCP 길이 mm (기본 {common.TCP_MM:g} = 실측, 세진 config 는 200)")
    ap.add_argument("--show-pose", action="store_true", help="로봇 없이 BASKET_VIEW_POSE 의 TCP · 카메라 방향만 계산하고 끝")
    args = ap.parse_args(argv)

    pos = common.apply_positions(args.positions)
    common.set_tcp_length(args.tcp_length)
    config = common.sejin_config()
    target = list(config.BASKET_VIEW_POSE)
    print(f"[capture] ROS_DOMAIN_ID={common.domain()} · positions: {pos['file'] or '없음'} · "
          f"봉투 촬영 자세 {'티칭됨' if pos['basket_view_taught'] else '예시값'} {target}")
    common.print_pose_report(common.pose_report(common.assumed_posx(target)), "BASKET_VIEW_POSE 계산 (FK)")
    if args.show_pose:
        return 0
    check_args(args, pos)

    robot = RobotIO(allow_motion=args.move)
    posx0, posj0 = robot.read()
    print(f"[capture] 지금 자세: 관절 {[round(v, 1) for v in posj0]} · TCP {[round(v, 1) for v in posx0]}")

    if args.move:
        diff = max(abs(a - b) for a, b in zip(posj0, target))
        print(f"[capture] --move: 관절 {[round(v, 1) for v in posj0]} → {target} (최대 {diff:.1f}°, "
              f"속도 {args.vel:g} deg/s · 가속도 {args.acc:g}) — 그리퍼는 건드리지 않음")
        if not ask("   팔이 움직입니다. 주변을 확인했으면 y 를 입력하세요 [y/N]: ", answer):
            print("[capture] 취소 — 움직이지 않았습니다")
            return 1
        t0 = time.time()
        ret = robot.movej_slow(target, args.vel, args.acc)
        print(f"[capture] movej 끝 (ret={ret}, {time.time() - t0:.1f}초)")
        if ret not in (0, None):
            sys.exit(f"❌ movej 실패 (ret={ret}) — 촬영하지 않음")
        time.sleep(config.SETTLE_SEC)

    posx, posj = robot.read()
    rep = common.pose_report(posx)
    common.print_pose_report(rep, "촬영 자세 (로봇에서 읽은 TCP)")
    tcp = common.tcp_check(posx, posj)
    print(f"[TCP 설정] {tcp['note']}")

    pub = None
    camera_source = "ros_camera"
    if args.fake_camera is not None:
        from fake_camera import FakeCameraPublisher, make_shots
        n = args.shots or config.BAG_SHOTS
        fake = make_shots(None if args.fake_camera == "synth" else args.fake_camera, posx=posx, n=n)
        pub = FakeCameraPublisher(fake)
        camera_source = "fake_camera"
        print(f"[capture] 가짜 카메라 발행 시작 ({'합성 장면, 지금 TCP 자세에서 본 모습' if args.fake_camera == 'synth' else args.fake_camera})")
        time.sleep(0.5)

    import rclpy
    from vision.camera import Camera
    cam = Camera()
    shots = []
    try:
        for i in range(args.shots or config.BAG_SHOTS):
            shots.append(cam.capture(rclpy))
            c, d, _ = shots[-1]
            print(f"  사진 {i + 1}: 컬러 {c.shape[1]}x{c.shape[0]}, 깊이 0 비율 {(d == 0).mean() * 100:.1f}%")
    finally:
        cam.destroy_node()
        if pub:
            pub.stop()

    posx1, posj1 = robot.read()
    moved = max(abs(a - b) for a, b in zip(posj, posj1))
    if moved > 0.2:
        print(f"⚠️ 찍는 동안 관절이 {moved:.2f}° 움직였습니다 — 다시 찍으세요")

    out = args.out or str(common.new_out_dir("capture") / "capture.npz")
    common.save_capture(out, shots, tcp_posx=posx, tcp_posj=posj, tcp_source="robot", camera_source=camera_source,
                        positions=pos, meta={"moved": bool(args.move), "vel": args.vel, "acc": args.acc,
                                             "pose_report": rep, "tcp_check": tcp, "joints_change_during_capture": round(moved, 3)})
    print(f"\n저장: {out}")
    print(f"  키: {', '.join(common.NPZ_KEYS)}")
    print(f"  다음: python3 plan_basket_offline.py {out}   ·   python3 camera_only.py --npz {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
