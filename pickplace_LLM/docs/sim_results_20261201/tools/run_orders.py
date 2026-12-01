"""robot_server --sim --fixed-shelf 와 같은 설정으로 SimBackend.pack 을 ROS 없이 돌린다 (팀 코드 수정 없음).
  python3 run_orders.py [--shelf 파일] [--box x y yaw z] [--priority weight|llm] 주문 ...
시간 = 가상 팔이 실제 속도(speed=1)로 움직였을 때의 추정 시간 (sleep 은 건너뛰고 더함)
"""
import argparse, contextlib, io, os, sys, time, json
_LLM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))   # pickplace_LLM (이 파일 기준)
PP_DIR = os.path.join(_LLM, "pickplace_sam3")
sys.path.insert(0, PP_DIR)
os.chdir(PP_DIR)
import config  # noqa

ap = argparse.ArgumentParser()
ap.add_argument("--shelf", default=os.path.join(PP_DIR, "data", "fixed_shelf.json"))
ap.add_argument("--box", type=float, nargs=4, metavar=("x", "y", "yaw", "z"))
ap.add_argument("--priority", default="weight")
ap.add_argument("--fill", action="store_true", help="매대 개수를 주문 개수 이상으로 (재고 부족 질문 없이)")
ap.add_argument("-v", action="store_true")
ap.add_argument("--view", action="store_true", help="robot_server --sim --fixed-shelf 처럼 촬영 자세로 감")
ap.add_argument("orders", nargs="+")
a = ap.parse_args()
config.PICK_PRIORITY = a.priority
if a.box:
    config.BASKET_CENTER[:3] = [a.box[0], a.box[1], a.box[3]]
    config.BASKET_YAW = a.box[2]
    if a.box[2] == 90.0:
        config.BASKET_CENTER[5] = -90.0
import robot_server as RS  # noqa
from robot.robot_arm import MotionError, PlaceFailed  # noqa

print(f"상자 중심 {config.BASKET_CENTER[:3]} yaw {config.BASKET_YAW} 크기 {config.BASKET_SIZE} 벽 {config.BOX_WALL_HEIGHT} "
      f"positions.json={'있음' if os.path.exists(config.POSITIONS_FILE) else '없음(예시값)'} 매대={os.path.basename(a.shelf)} 순서={a.priority}")
for order in a.orders:
    items = {k: int(v) for k, v in (p.split("=") for p in order.split(","))}
    b = RS.SimBackend(1.0, lambda *x: None, shelf_file=a.shelf)
    if not a.view:                                   # 실물 FixedShelfBackend 와 같게: 촬영 자세로 가지 않고 대기 자세에서 출발
        b.view_moves = False
        b.before_pick = lambda slot: b.arm.home()
    clock = [0.0]
    b.arm._sleep = lambda dt: clock.__setitem__(0, clock[0] + max(dt, 0))
    b.pp.use_box_guard()
    robot = {p["id"] for p in b.products}
    staff = {k: v for k, v in items.items() if k not in robot}
    items = {k: v for k, v in items.items() if k in robot}
    have = b.shelf.counts()
    short = {k: (v, have.get(k, 0)) for k, v in items.items() if have.get(k, 0) < v}
    buf = io.StringIO()
    err, t0 = "", time.time()
    done, skipped = {}, []
    with contextlib.redirect_stdout(buf):
        try:
            done, skipped = b.pack(items, lambda *x, **k: None)
        except PlaceFailed as e:
            err = f"PlaceFailed: {e}"
        except MotionError as e:
            err = f"MotionError: {e}"
        except Exception as e:
            err = f"{type(e).__name__}: {e}"
    seq = RS.PP.order_sequence(items, b.info) if a.priority != "llm" else (b.pp.last_plan or {}).get("sequence")
    print(json.dumps(dict(order=order, staff=staff, shelf_short=short, seq=seq, done=done, skipped=skipped, error=err,
                          sim_sec=round(clock[0], 1), calc_sec=round(time.time() - t0, 1)), ensure_ascii=False), flush=True)
    if a.v or err:
        print(buf.getvalue()[-3000:])
