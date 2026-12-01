"""가상 팔(SimArm)로 실물 코드 경로(FixedShelfBackend 와 같이 대기 자세에서 출발)를 돌리며 움직임을 기록 → scene_check
  python3 rec_sim.py 매대파일 주문 ...     (상자 (500, 6, z10), 긴 쪽 90°, 벽 200)"""
import io, json, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scene_check as SC                                   # 경로 · collision 패치 포함
import numpy as np
import config
config.BASKET_CENTER[:3] = [500.0, 6.0, 10.0]; config.BASKET_YAW = 90.0; config.BASKET_CENTER[5] = -90.0
config.PICK_PRIORITY = "weight"
for kv in filter(None, os.environ.get("SPEC", "").split(";")):     # (검사 전용) 상품 크기를 이 프로세스에서만 바꿔 봄: SPEC="pepero:155,75,25"
    k, v = kv.split(":")
    config.PRODUCT_SPECS[k] = dict(config.PRODUCT_SPECS[k], size=tuple(float(x) for x in v.split(",")))
import robot_server as RS


class Tee(io.TextIOBase):
    def __init__(self):
        self.phase, self.lines = "", []

    def write(self, s):
        for line in s.splitlines():
            t = line.strip()
            if t.startswith("[") or t.startswith("🛑") or t.startswith("⚠"):
                self.phase = t[:90]
                self.lines.append(t)
        return len(s)


def snap_placed(pp):
    return [dict(pid=p.pid, x=p.x, y=p.y, du=p.du, dv=p.dv, base=p.base, top=p.top, stackable=p.stackable) for p in pp.placed]


def run(shelf_file, order, verbose=False):
    data = json.load(open(shelf_file, encoding="utf-8"))
    items = {k: int(v) for k, v in (s.split("=") for s in order.split(","))}
    b = RS.SimBackend(1.0, lambda *a: None, shelf_file=shelf_file)
    b.view_moves = False
    b.before_pick = lambda slot: b.arm.home()
    clock = [0.0]
    frames = []
    tee = Tee()
    arm = b.arm
    arm._sleep = lambda dt: clock.__setitem__(0, clock[0] + max(dt, 0))

    def on_state(q, w):
        h = arm.held
        held = None
        if h is not None and "T_tcp_item" in h:
            held = dict(pid=h["pid"], length=h["length"], width=h["width"], height=h["height"],
                        T_world=(arm.tcp_matrix() @ h["T_tcp_item"]).tolist())
        frames.append(dict(t=clock[0], q=list(q), w=float(w), held=held, placed=snap_placed(b.pp),
                           shelf=b.shelf.visible_slots(), phase=tee.phase))
    arm.on_state = on_state
    robot_ids = {p["id"] for p in b.products}
    staff = {k: v for k, v in items.items() if k not in robot_ids}
    items = {k: v for k, v in items.items() if k in robot_ids}
    have = b.shelf.counts()
    short = {k: [v, have.get(k, 0)] for k, v in items.items() if have.get(k, 0) < v}
    items = {k: min(v, have.get(k, 0)) for k, v in items.items()}            # 웹에서 '있는 만큼' 고른 것처럼
    items = {k: v for k, v in items.items() if v > 0}
    err = ""
    out = sys.stdout
    sys.stdout = tee
    try:
        b.pp.use_box_guard()
        done, skipped = b.pack(items, lambda *a, **k: None)
    except Exception as e:
        done, skipped, err = {}, [], f"{type(e).__name__}: {e}"
    finally:
        sys.stdout = out
    order_in = [p.pid for p in b.pp.placed]
    j6 = sum(abs(a["q"][5] - b_["q"][5]) for a, b_ in zip(frames, frames[1:]))
    res = SC.analyze(frames, data)
    if verbose:
        print("\n".join(tee.lines))
    return dict(order=order, done=done, skipped=[list(s) for s in skipped], staff=staff, shelf_short=short, error=err,
                placed_order=order_in, sim_sec=round(clock[0], 1), j6_travel_deg=round(j6), worst=res,
                motion_error=("MotionError" in err) or any("동작 실패" in s[1] for s in skipped))


if __name__ == "__main__":
    shelf = sys.argv[1]
    verbose = os.environ.get("VERBOSE") == "1"
    for o in sys.argv[2:]:
        print(json.dumps(run(shelf, o, verbose), ensure_ascii=False), flush=True)
