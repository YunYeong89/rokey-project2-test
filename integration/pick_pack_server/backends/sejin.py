"""세진 놓기 (pickplace_LLM/pickplace_sam2) — 원준이 잡아 든 물건을 봉투(상자)에 놓기. 세진 코드는 import 만 (고치지 않음)

세진 코드에는 "들고 있는 물건만 놓기" 함수가 따로 없어 이렇게 조합:
  start_order   : PickPlace.new_bag() · use_box_guard() · ensure_bag()        (빈손, 봉투 촬영 자세로 감)
  prepare(pid)  : PickPlace.prepare_basket(pid) → None 이면 "자리 없음"      (빈손일 때만 — 봉투 안 물건을 옮길 수 있음)
  place(pid)    : held_front=True (원준은 수평으로 잡음) + held_dir · held_grasp_h → PickPlace.place_in_basket(pid)
                  PlaceFailed = 그리퍼를 열지 않고 쥔 채 물러남 → "들고 있음" 으로 멈춤
  finish_order  : 빈손이 확실할 때만 arm.movej(config.JREADY) (그리퍼는 건드리지 않음)

⚠️ 절대 쓰지 않는 것 (주문 중 물건을 떨어뜨릴 수 있음)
  - DoosanArm.home(): 대기 자세로 간 뒤 gripper.release() 로 그리퍼를 엶
  - robot_server.RealBackend: 만들 때 home() 을 부름
  - PickPlace.run_order / run_sequence / run_nearest: 세진 자기 잡기 + 끝에 home()
DoosanArm · PickPlace 는 서버가 켜져 있는 동안 하나로 유지 (주문 안에서 reserved_spot · placed 가 이어지게)
"""
import json
import math
import sys
from pathlib import Path

WONJUN_LIFT_MM = 10.0       # 원준 pick 은 쥔 뒤 10mm 들고 뺌 (origin/package LOG.md, detection.py execute)


class SejinPlacer:
    def __init__(self, pickplace_dir, gripper="ros", detector=None, shelf_z=None, log=None, factory=None):
        """factory(): (arm, pp, mods) — 테스트에서 가짜로 바꿈. mods: {"config", "PlaceFailed"}"""
        self.dir = Path(pickplace_dir)
        self.gripper, self.detector, self.shelf_z, self.log = gripper, detector, shelf_z, log
        self.factory = factory or self._make
        self.arm = self.pp = self.mods = None

    def _info(self, text):
        if self.log:
            self.log.info(text)

    def _make(self):
        if str(self.dir) not in sys.path:
            sys.path.insert(0, str(self.dir))
        import config                                   # 세진 config (pickplace_sam2/config.py)
        from logic import pick_place as PP
        from robot.robot_arm import DoosanArm, PlaceFailed
        from vision.camera import Camera
        from vision.factory import make_detector
        arm = DoosanArm(gripper=self.gripper)          # home() 을 부르지 않음 (그리퍼를 엶)
        pp = PP.PickPlace(arm, Camera(), make_detector(self.detector), PP.load_products())
        return arm, pp, {"config": config, "PlaceFailed": PlaceFailed}

    def _ready(self):
        if self.pp is None:
            self.arm, self.pp, self.mods = self.factory()
            self._info(f"  [sejin] DoosanArm + PickPlace 준비 (gripper={self.gripper}) — home() 은 쓰지 않음")
        return self.pp

    # ------------------------------------------------------------ 주문
    def start_order(self, order_id, items):
        pp = self._ready()
        pp.new_bag()
        pp.use_box_guard()
        pp.ensure_bag()

    def prepare(self, item):
        spot = self._ready().prepare_basket(item.pid)
        if spot is None:
            self._info(f"  [sejin] {item.name}: 봉투에 놓을 자리 없음 → 건너뜀 (잡기 전)")
        return spot is not None

    def unprepare(self, item):
        if self.pp is not None:
            self.pp.reserved_spot = None
            self.pp.box_spot = None

    def place(self, item, pick_result):
        pp = self._ready()
        held = self.held_values(item, pick_result)
        pp.held_front, pp.held_oriented, pp.held_height = True, False, None
        pp.held_dir, pp.held_grasp_h = held["held_dir"], held["held_grasp_h"]
        self._info(f"  [sejin] {item.name}: held_front=True, held_dir={held['held_dir']} ({held['dir_from']}), "
                   f"held_grasp_h={held['held_grasp_h']} ({held['grasp_h_from']})")
        for w in held["warnings"]:
            self._info(f"  [sejin] ⚠️ {w}")
        try:
            pp.place_in_basket(item.pid)
        except self.mods["PlaceFailed"] as e:
            return {"ok": False, "holding": True, "at_ready": getattr(e, "at_ready", None), "error": str(e), "held": held}
        return {"ok": True, "held": held}

    def finish_order(self, empty_hand):
        if self.arm is None:
            return
        if not empty_hand:
            self._info("  [sejin] 들고 있을 수 있어 대기 자세로 가지 않음 (그 자리에 둠)")
            return
        jready = self.mods["config"].JREADY
        self._info(f"  [sejin] 빈손 → movej 대기 자세 {jready} (그리퍼는 건드리지 않음 — home() 대신)")
        self.arm.movej(jready)

    # ------------------------------------------------------------ 원준 결과 → 세진 held_* 값
    def held_values(self, item, pick_result):
        """원준 결과(TCP 자세 zyz, 그리퍼 폭)로 held_dir(다가간 수평 방향) · held_grasp_h(상품 바닥에서 쥔 높이 mm)
        못 구하면 None (세진 기본: 방향은 자리마다 고름, 높이는 상품 높이 절반) + 경고"""
        out = {"held_dir": None, "dir_from": "기본값 (세진이 고름)", "held_grasp_h": None,
               "grasp_h_from": "기본값 (상품 높이 절반)", "warnings": []}
        tcp = (pick_result or {}).get("robot_tcp_mm_zyz_deg")
        if not (isinstance(tcp, (list, tuple)) and len(tcp) >= 6):
            out["warnings"].append("원준 결과에 robot_tcp_mm_zyz_deg 가 없어 held_dir · held_grasp_h 를 기본값으로")
            return out
        x, y, z, a, b, _c = (float(v) for v in tcp[:6])
        # 두산 ZYZ: 툴 z 축(다가가는 방향) = (cos a · sin b, sin a · sin b, cos b)
        ax, ay, az = math.cos(math.radians(a)) * math.sin(math.radians(b)), math.sin(math.radians(a)) * math.sin(math.radians(b)), math.cos(math.radians(b))
        if abs(az) < math.sin(math.radians(20)) and math.hypot(ax, ay) > 1e-6:
            n = math.hypot(ax, ay)
            out["held_dir"] = (round(ax / n, 4), round(ay / n, 4), 0.0)
            out["dir_from"] = f"TCP 자세 zyz({a:.1f}, {b:.1f}) 의 툴 z 축"
        else:
            out["warnings"].append(f"TCP 툴 z 축이 수평이 아님 (b={b:.1f}°) — held_dir 기본값")
        shelf_z, src = self._shelf_z(item.pid)
        height = self._item_height(item.pid)
        if shelf_z is None:
            out["warnings"].append(f"{item.pid} 선반 높이를 몰라 held_grasp_h 기본값 (--shelf-z 또는 fixed_shelf.json)")
            return out
        h = z - WONJUN_LIFT_MM - shelf_z
        if height and 0 < h < height:
            out["held_grasp_h"] = round(h, 1)
            out["grasp_h_from"] = f"TCP z {z:.1f} - 들기 {WONJUN_LIFT_MM:g} - 선반 z {shelf_z:.1f} ({src})"
        else:
            out["warnings"].append(f"계산한 쥔 높이 {h:.1f}mm 가 상품 높이 {height}mm 범위 밖 — held_grasp_h 기본값")
        return out

    def _shelf_z(self, pid):
        if self.shelf_z is not None:
            return float(self.shelf_z), "--shelf-z"
        try:
            d = json.loads((self.dir / "data" / "fixed_shelf.json").read_text(encoding="utf-8"))
            z = d["products"][pid]["z"]
            return float(z), "fixed_shelf.json"
        except (OSError, ValueError, KeyError, TypeError):
            return None, None

    def _item_height(self, pid):
        try:
            return float(self.pp.item(pid).height)
        except Exception:                               # noqa: BLE001
            return None
