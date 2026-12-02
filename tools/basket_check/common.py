"""봉투(장바구니) 인식 테스트 도구 공통 — 세진 코드(pickplace_LLM/pickplace_sam2)는 import 만 하고 고치지 않는다

  - 경로: 세진 폴더를 sys.path 에 넣음 (세진 config · vision · logic 을 그대로 씀)
  - 도메인 규칙: 가상 테스트(--fake-camera · --move)는 ROS_DOMAIN_ID=73 에서만 (70 은 팀원 실물 로봇)
  - positions.json: --positions 경로를 받아 이 프로세스의 config 에만 적용 (세진 폴더에 복사하지 않음)
  - 출력: 세진 data/ 대신 우리 out 폴더로 (config 의 출력 경로를 이 프로세스에서만 바꿈)
  - 캡처 npz 저장 · 읽기, 카메라 자세 점검, 겹친 그림
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SEJIN = Path(os.environ.get("PICKPLACE_DIR", REPO / "pickplace_LLM" / "pickplace_sam2"))
OUT = Path(os.environ.get("BASKET_CHECK_OUT", HERE / "out"))
TEST_DOMAIN = "73"
ROBOT_DOMAIN = "70"
TEST_ENV = ("export ROS_DOMAIN_ID=73", "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
# 실제 플랜지~TCP 길이 (mm) — 2026-12-02 사용자 확인. 세진 config.GRIPPER_LENGTH(200, "재서 바꾸기")와 다름 → 이 도구들에서만 이 값으로
TCP_MM = float(os.environ.get("BASKET_TCP_MM", "238.5"))

if str(SEJIN) not in sys.path:
    sys.path.insert(0, str(SEJIN))


def sejin_config():
    import config                                   # 세진 config.py (import 할 때 세진 폴더의 positions.json 을 읽음)
    return config


# ------------------------------------------------------------ 도메인
def domain():
    return os.environ.get("ROS_DOMAIN_ID", "0")


def require_test_domain(what):
    """가상 테스트(--fake-camera, --move)는 73 에서만. 아니면 이유를 출력하고 종료"""
    d = domain()
    if d == TEST_DOMAIN:
        return
    why = ("팀원이 70 에서 실물 로봇을 쓰는 중이라 거부합니다" if d == ROBOT_DOMAIN
           else f"ROS_DOMAIN_ID={d} — 가상 테스트 도메인(73)이 아닙니다")
    sys.exit(f"❌ {what} 은(는) ROS_DOMAIN_ID=73 에서만 실행합니다. {why}.\n   새 터미널에서:\n     "
             + "\n     ".join(TEST_ENV))


# ------------------------------------------------------------ positions.json
def apply_positions(path=None):
    """세진 config 에 티칭 좌표 적용 → {"file", "taught", "untaught", "basket_view_taught"}
    path 가 있으면 그 파일을 이 프로세스의 config 에만 적용 (세진 폴더에 복사하지 않음)"""
    config = sejin_config()
    src = config.POSITIONS_FILE if os.path.exists(config.POSITIONS_FILE) else None
    if path:
        path = str(Path(path).expanduser().resolve())
        if not os.path.exists(path):
            sys.exit(f"❌ --positions 파일이 없습니다: {path}")
        orig = config.POSITIONS_FILE
        config.POSITIONS_FILE = path
        try:
            taught = config._load_taught_positions()               # 세진 함수 그대로 (파일 경로만 이 프로세스에서 바꿈)
        finally:
            config.POSITIONS_FILE = orig
        config._TAUGHT = set(config._TAUGHT) | set(taught)
        config.UNTAUGHT_POSITIONS = [n for n in [f"촬영 자세({s})" for s in config.VIEW_POSES]
                                     + ["봉투 촬영 자세", "봉투 바닥 중심", "내려놓는 곳"] if n not in config._TAUGHT]
        src = path
    return {"file": src, "taught": sorted(getattr(config, "_TAUGHT", [])), "untaught": list(config.UNTAUGHT_POSITIONS),
            "basket_view_taught": "봉투 촬영 자세" not in config.UNTAUGHT_POSITIONS,
            "basket_center_taught": "봉투 바닥 중심" not in config.UNTAUGHT_POSITIONS}


def set_floor_z(z=None):
    """봉투 바닥 높이(로봇 base z, mm)를 이 프로세스에서만 바꿈 — positions.json 의 '봉투 바닥 중심' 이 없을 때 (세진 기본 0 = 로봇 받침 높이)"""
    if z is None:
        return None
    config = sejin_config()
    before = float(config.BASKET_CENTER[2])
    config.BASKET_CENTER = [config.BASKET_CENTER[0], config.BASKET_CENTER[1], float(z)] + list(config.BASKET_CENTER[3:])
    print(f"[바닥] 봉투 바닥 높이 z={float(z):g}mm 로 계산 (세진 값 {before:g}mm → 이 실행만)")
    return float(z)


def set_center(xy=None):
    """봉투 기준 자리 (x, y mm, positions.json '봉투 바닥 중심' 대신) 를 이 프로세스에서만 — 높이 · 방향은 그대로"""
    if not xy:
        return None
    config = sejin_config()
    config.BASKET_CENTER = [float(xy[0]), float(xy[1])] + list(config.BASKET_CENTER[2:])
    print(f"[기준 자리] 봉투 기준 자리 ({xy[0]:g}, {xy[1]:g}) 로 (이 실행만 — positions.json 대신)")
    return tuple(xy)


def set_bag_size(size=None):
    """봉투 직사각형 크기 (긴 쪽, 짧은 쪽 mm) 를 이 프로세스에서만 바꿈 — 세진 BAG_LONG · BAG_SHORT(200x150 고정)"""
    if not size:
        return None
    config = sejin_config()
    before = (config.BAG_LONG, config.BAG_SHORT)
    config.BAG_LONG, config.BAG_SHORT = float(size[0]), float(size[1])
    config.BASKET_SIZE = (float(size[0]), float(size[1]))
    print(f"[봉투 크기] {size[0]:g}x{size[1]:g}mm 로 계산 (세진 {before[0]:g}x{before[1]:g} → 이 실행만)")
    return tuple(size)


def set_tcp_length(mm=None):
    """세진 계산(FK · 그리퍼 길이)에 쓰는 플랜지~TCP 길이를 이 프로세스에서만 바꿈 (세진 config.py 는 그대로)"""
    config = sejin_config()
    mm = TCP_MM if mm is None else float(mm)
    before = float(config.GRIPPER_LENGTH)
    config.GRIPPER_LENGTH = mm
    print(f"[TCP] 플랜지~TCP {mm:g}mm 로 계산" + (f" (세진 config {before:g}mm → 이 실행만)" if abs(before - mm) > 0.05 else ""))
    return mm


def redirect_outputs(out_dir):
    """세진 코드가 쓰는 결과 그림 · json 경로를 out_dir 로 (이 프로세스의 config 만 바꿈, 세진 data/ 에 안 씀)"""
    config = sejin_config()
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    for name, fn in (("LAST_BAG_IMAGE", "last_bag.jpg"), ("BAG_RECT_FILE", "bag_rect.json"),
                     ("LAST_BASKET_IMAGE", "last_basket.png"), ("LAST_DETECTION_IMAGE", "last_detection.jpg")):
        if hasattr(config, name):
            setattr(config, name, str(out_dir / fn))


def set_bag_prompts(prompts):
    """봉투를 찾을 말을 이 프로세스에서만 바꿈 (세진 config.py 는 그대로) → 지금 쓰는 목록"""
    config = sejin_config()
    if prompts:
        config.BAG_PROMPTS = list(prompts)
    print(f"[bag] 찾을 말: {config.BAG_PROMPTS}" + (" (이 실행만 바꿈)" if prompts else " (세진 기본)"))
    return list(config.BAG_PROMPTS)


def new_out_dir(name):
    d = OUT / f"{time.strftime('%Y%m%d_%H%M%S')}_{name}"
    d.mkdir(parents=True, exist_ok=True)
    return d


# ------------------------------------------------------------ 캡처 npz
NPZ_KEYS = ("color", "depth", "intrinsics", "image_size", "tcp_posx", "tcp_posj", "tcp_source", "camera_source",
            "basket_view_pose", "basket_center", "basket_size", "basket_yaw", "positions_file", "ros_domain_id",
            "created", "meta")


def save_capture(path, shots, tcp_posx=None, tcp_posj=None, tcp_source="none", camera_source="ros_camera", meta=None,
                 positions=None):
    """shots: [(컬러 BGR, 깊이 mm uint16, 내부값 {fx, fy, ppx, ppy})] → npz (키: NPZ_KEYS)"""
    config = sejin_config()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    colors = np.stack([s[0] for s in shots]).astype(np.uint8)
    depths = np.stack([s[1] for s in shots]).astype(np.uint16)
    k = shots[0][2]
    nan6 = np.full(6, np.nan)
    np.savez_compressed(
        path,
        color=colors, depth=depths,
        intrinsics=np.array([k["fx"], k["fy"], k["ppx"], k["ppy"]], float),
        image_size=np.array([colors.shape[2], colors.shape[1]]),                       # (가로, 세로)
        tcp_posx=np.array(tcp_posx, float) if tcp_posx is not None else nan6,
        tcp_posj=np.array(tcp_posj, float) if tcp_posj is not None else nan6,
        tcp_source=np.array(tcp_source),                                               # robot / assumed_fk / none
        camera_source=np.array(camera_source),                                         # ros_camera / fake_camera / synthetic
        basket_view_pose=np.array(config.BASKET_VIEW_POSE, float),
        basket_center=np.array(config.BASKET_CENTER, float),
        basket_size=np.array(config.BASKET_SIZE, float),
        basket_yaw=np.array(float(config.BASKET_YAW)),
        positions_file=np.array(str((positions or {}).get("file") or "")),
        ros_domain_id=np.array(domain()),
        created=np.array(time.strftime("%Y-%m-%d %H:%M:%S")),
        meta=np.array(json.dumps(meta or {}, ensure_ascii=False)),
    )
    return path


def load_capture(path):
    """npz → dict (shots: [(컬러, 깊이, 내부값)], tcp_posx / tcp_posj: list 또는 None, ...)"""
    z = np.load(path, allow_pickle=False)
    fx, fy, ppx, ppy = (float(v) for v in z["intrinsics"])
    intr = {"fx": fx, "fy": fy, "ppx": ppx, "ppy": ppy}
    shots = [(z["color"][i], z["depth"][i], dict(intr)) for i in range(z["color"].shape[0])]
    posx, posj = z["tcp_posx"], z["tcp_posj"]
    return {"shots": shots, "intrinsics": intr,
            "tcp_posx": None if np.isnan(posx).any() else [float(v) for v in posx],
            "tcp_posj": None if np.isnan(posj).any() else [float(v) for v in posj],
            "tcp_source": str(z["tcp_source"]), "camera_source": str(z["camera_source"]),
            "basket_view_pose": [float(v) for v in z["basket_view_pose"]],
            "basket_center": [float(v) for v in z["basket_center"]],
            "created": str(z["created"]), "meta": json.loads(str(z["meta"])), "keys": list(z.files)}


def assumed_posx(joints=None):
    """로봇 없이: 관절(기본 BASKET_VIEW_POSE) → 계산한 TCP 자세 (FK, 대략 — 실제 TCP 설정과 다를 수 있음)"""
    config = sejin_config()
    from robot.sim_arm import fk, matrix_to_pose
    return matrix_to_pose(fk(joints or config.BASKET_VIEW_POSE))


def tcp_check(posx, posj):
    """로봇이 알려 준 TCP 가 세진 계산(그리퍼 끝 GRIPPER_LENGTH)과 맞는지 — 펜던트 TCP 설정 확인용
    → {"tcp_mm": 추정 플랜지~TCP 길이, "expected": GRIPPER_LENGTH, "ok": bool, "error_mm": 위치 차이, "note"}"""
    config = sejin_config()
    from robot.sim_arm import fk
    p = np.array(posx[:3], float)
    F = fk(posj, tcp=0.0)
    d = F[:3, :3].T @ (p - F[:3, 3])                       # 플랜지 좌표에서 본 TCP 위치
    exp = float(config.GRIPPER_LENGTH)
    err = float(np.linalg.norm(fk(posj)[:3, 3] - p))
    ok = err < 15.0
    if ok:
        note = f"✅ 로봇 TCP = 그리퍼 끝 ({d[2]:.0f}mm) — 세진 계산과 맞음 (차이 {err:.1f}mm)"
    elif abs(d[2]) < 15.0 and math.hypot(d[0], d[1]) < 15.0:
        note = (f"⚠️ 로봇 TCP = 플랜지 (0mm) — 세진은 그리퍼 끝 {exp:.0f}mm 로 계산하므로 카메라 좌표가 {err:.0f}mm 어긋남. "
                "가상 로봇(sodvir)은 TCP 를 안 정해서 이렇게 나옴. 실물은 펜던트 TCP 설정 확인")
    else:
        note = f"⚠️ 로봇 TCP 가 플랜지에서 ({d[0]:.0f}, {d[1]:.0f}, {d[2]:.0f})mm — 세진 기대 {exp:.0f}mm 와 {err:.0f}mm 차이"
    return {"tcp_mm": [round(float(v), 1) for v in d], "expected_mm": exp, "error_mm": round(err, 1), "ok": ok, "note": note}


# ------------------------------------------------------------ 카메라 자세 점검
def pose_report(posx):
    """TCP 자세 → 카메라 위치 · 보는 방향 · 광축이 봉투 바닥 높이에 닿는 곳 · 봉투 중심까지 거리"""
    config = sejin_config()
    from vision import geometry as G
    T = G.pose_matrix(posx) @ G._GRIPPER2CAM
    cam, axis = T[:3, 3], T[:3, 2]
    floor = float(config.BASKET_CENTER[2])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -float(axis[2])))))
    out = {"tcp_posx": [round(float(v), 1) for v in posx], "camera_pos": [round(float(v), 1) for v in cam],
           "optical_axis": [round(float(v), 3) for v in axis], "tilt_from_down_deg": round(tilt, 1),
           "looks_down": bool(axis[2] < -0.9), "height_above_floor": round(float(cam[2] - floor), 1),
           "hit_floor_xy": None, "dist_to_basket_center": None, "basket_center": [float(v) for v in config.BASKET_CENTER[:3]]}
    if axis[2] < -1e-6:
        t = (floor - cam[2]) / axis[2]
        hit = cam + t * axis
        out["hit_floor_xy"] = [round(float(hit[0]), 1), round(float(hit[1]), 1)]
        out["dist_to_basket_center"] = round(float(math.hypot(hit[0] - config.BASKET_CENTER[0], hit[1] - config.BASKET_CENTER[1])), 1)
    return out


def print_pose_report(rep, title="카메라 자세"):
    ok_down = "✅ 아래를 봄" if rep["looks_down"] else "⚠️ 아래를 보지 않음"
    print(f"[{title}] TCP {rep['tcp_posx']}")
    print(f"  카메라 위치 {rep['camera_pos']} (봉투 바닥 위 {rep['height_above_floor']}mm), 광축 {rep['optical_axis']} "
          f"→ 수직에서 {rep['tilt_from_down_deg']}° {ok_down}")
    if rep["hit_floor_xy"] is not None:
        near = "✅ 봉투 중심 위쪽" if rep["dist_to_basket_center"] <= 60 else "⚠️ 봉투 중심에서 벗어남"
        print(f"  광축이 바닥에 닿는 곳 {rep['hit_floor_xy']} ↔ 봉투 중심 {rep['basket_center'][:2]}: "
              f"{rep['dist_to_basket_center']}mm {near}")


# ------------------------------------------------------------ 흰 비닐 = 봉투 (우리 상품에는 흰색이 없음)
WHITE_SAT_MAX, WHITE_VAL_MIN = 70, 85      # HSV (0~255): 비닐은 카메라에서 살짝 푸르게 보여 채도 중앙값 ~43 (2026-12-02 실측)


def white_to_floor(color, depth, intr, posx, sat_max=None, val_min=None, margin=60.0):
    """봉투 직사각형(+margin) 안의 흰 픽셀 깊이를 '봉투 바닥까지의 거리'로 바꿈 → 흰 비닐(벽 · 주름 · 구멍)은 빈 바닥으로 보임.
    흰색이 아닌 픽셀(물건)은 그대로. config 의 BASKET_CENTER(바닥 높이 포함) · BASKET_SIZE · BASKET_YAW 기준 → (새 깊이, 바꾼 픽셀 mask)"""
    import cv2
    config = sejin_config()
    from vision import geometry as G
    val_min = WHITE_VAL_MIN if val_min is None else val_min
    sat_max = WHITE_SAT_MAX if sat_max is None else sat_max
    h, w = depth.shape
    vs, us = np.mgrid[0:h, 0:w]
    T = G.pose_matrix(posx) @ G._GRIPPER2CAM
    d = np.stack([(us - intr["ppx"]) / intr["fx"], (vs - intr["ppy"]) / intr["fy"], np.ones((h, w))], -1) @ T[:3, :3].T
    cx, cy, floor = config.BASKET_CENTER[:3]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (floor - T[2, 3]) / d[..., 2]                      # 카메라 z=1 광선 → t 가 곧 깊이(mm)
    # 픽셀의 위치: 깊이가 있으면 실제로 잰 3D 점 (높은 벽 · 테두리도 제자리), 깊이 0 이면 바닥까지 광선
    zd = depth.astype(float)
    k = np.where(zd > 0, zd, t)
    X, Y = T[0, 3] + k * d[..., 0] - cx, T[1, 3] + k * d[..., 1] - cy
    a = math.radians(config.BASKET_YAW)
    u, v = X * math.cos(a) + Y * math.sin(a), -X * math.sin(a) + Y * math.cos(a)
    L, S = config.BASKET_SIZE
    region = (t > 0) & (np.abs(u) <= L / 2 + margin) & (np.abs(v) <= S / 2 + margin)
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    white = region & (hsv[..., 1] <= sat_max) & (hsv[..., 2] >= val_min)
    out = depth.copy()
    out[white] = np.clip(t[white], 0, 65535).astype(np.uint16)
    return out, white


# ------------------------------------------------------------ 그림
def overlay(color, depth, mask=None, corners_px=None, center_px=None, hint_px=None, text=()):
    """컬러 위에: 깊이 0 = 빨강, 봉투 마스크 = 파랑 테두리 + 옅은 파랑, 직사각형 = 초록, 중심 = 빨강 점, 찾을 점 = 노랑"""
    import cv2
    img = color.copy()
    zero = depth == 0
    img[zero] = (0.4 * img[zero] + 0.6 * np.array([0, 0, 255])).astype(np.uint8)
    if mask is not None:
        m = mask.astype(bool)
        img[m] = (0.75 * img[m] + 0.25 * np.array([255, 120, 0])).astype(np.uint8)
        cs, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(img, cs, -1, (255, 120, 0), 2)
    if corners_px is not None:
        cv2.polylines(img, [np.asarray(corners_px, np.int32)], True, (0, 200, 0), 2)
    if center_px is not None:
        cv2.circle(img, (int(center_px[0]), int(center_px[1])), 6, (0, 0, 255), -1)
    if hint_px is not None:
        cv2.drawMarker(img, (int(hint_px[0]), int(hint_px[1])), (0, 220, 255), cv2.MARKER_CROSS, 22, 2)
    y = 28
    for line in text:
        cv2.putText(img, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
        y += 28
    return img


def side_by_side(left, right_path_or_img, height=None):
    """두 그림을 같은 높이로 붙임 (오른쪽이 없으면 왼쪽만)"""
    import cv2
    right = cv2.imread(str(right_path_or_img)) if isinstance(right_path_or_img, (str, Path)) else right_path_or_img
    if right is None:
        return left
    h = height or left.shape[0]
    resize = lambda im: cv2.resize(im, (max(1, int(im.shape[1] * h / im.shape[0])), h))   # noqa: E731
    return np.hstack([resize(left), resize(right)])
