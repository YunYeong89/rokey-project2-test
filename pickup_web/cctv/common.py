"""CCTV 프로세스 공통: 경로 · 토큰 · 칸 설정 파일 (웹 pickup 패키지를 import 하지 않음 — venv 에 fastapi 가 없어도 되게)

웹(pickup/config.py)과 같은 규칙:
  RUNTIME   PICKUP_RUNTIME_DIR 또는 pickup_web/data/runtime
  토큰      PICKUP_CCTV_TOKEN 환경 변수 또는 pickup_web/.env
"""
import json
import os
import time
from pathlib import Path

WEB = Path(__file__).resolve().parent.parent                  # pickup_web/
RUNTIME = Path(os.environ["PICKUP_RUNTIME_DIR"]).resolve() if os.environ.get("PICKUP_RUNTIME_DIR") else WEB / "data" / "runtime"
CCTV_DIR = RUNTIME / "cctv"
ROI_FILE = CCTV_DIR / "roi.json"
BASE_FILE = CCTV_DIR / "empty_base.png"                       # 빈 칸 기준 사진 (전체 화면, setup_roi.py 가 찍음)
MODEL_FILE = Path(__file__).resolve().parent / "models" / "pose_landmarker_lite.task"
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/"
             "pose_landmarker_lite.task")

# 칸 판단 기본값 (roi.json 에 같은 이름이 있으면 그 값)
DEFAULTS = {
    "pixel_threshold": 35,     # 빈 칸 기준 사진과 비교: 픽셀의 색 · 밝기 차이(0~255, 채널 중 최대)가 이 이상이면 '바뀜'
    "fill_ratio": 0.30,        # 바뀐 픽셀 비율이 이 이상이면 '있음'
    "stable_sec": 1.5,         # 가림이 끝난 뒤 이만큼 같은 상태여야 바뀐 것으로 봄
    "occlusion_margin": 20,    # 사람 관절이 칸 ROI (+ 이 여유 px) 안에 있으면 가림 → 판단 보류
    "method": "diff",          # 칸 판단 방법. "aruco" (칸 바닥 마커 보임 = 빈 칸) 는 자리만 — 아직 diff 로 동작
    "mask_rects": [],          # 판단에서 뺄 영역 [[x, y, w, h], ...] (나중: 로봇 팔이 지나가는 곳). 자리만 — 지금은 칸 안에만 적용
}


def read_token():
    tok = os.environ.get("PICKUP_CCTV_TOKEN", "")
    if tok:
        return tok
    try:
        for line in (WEB / ".env").read_text(encoding="utf-8").splitlines():
            k, sep, v = line.strip().partition("=")
            if sep and k.strip() == "PICKUP_CCTV_TOKEN":
                return v.strip().strip('"').strip("'")
    except OSError:
        pass
    return ""


def load_roi(path=ROI_FILE):
    """roi.json → {"slots": [{"slot": 1, "rect": [x, y, w, h]}, ...], 기본값 채움}. 없으면 FileNotFoundError"""
    cfg = json.loads(Path(path).read_text(encoding="utf-8"))
    out = {**DEFAULTS, **cfg}
    out["slots"] = [{"slot": int(s["slot"]), "rect": [int(v) for v in s["rect"]]} for s in cfg.get("slots", [])]
    return out


def save_roi(slots, frame_size, extra=None, path=ROI_FILE):
    cfg = {**DEFAULTS, **(extra or {}), "version": 1, "frame_size": list(frame_size),
           "slots": [{"slot": n, "rect": [int(v) for v in r]} for n, r in sorted(slots.items())],
           "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    tmp = Path(path).with_suffix(".tmp")
    tmp.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)
    return cfg


CAMERA_HELP = """[cctv] 카메라를 열지 못했어요 (번호 {camera}).
  macOS: 이 프로그램을 띄운 앱(터미널 · iTerm · VS Code)에 카메라 권한이 필요해요.
    시스템 설정 → 개인정보 보호 및 보안 → 카메라 → 그 앱을 켬 → 그 앱을 완전히 종료(⌘Q)했다가 다시 열기
    (처음이면 권한을 묻는 창이 뜰 수 있어요. 'not authorized to capture video' 오류가 이 경우)
  다른 앱(FaceTime, Zoom, 브라우저 키오스크)이 카메라를 쓰고 있으면 닫아 보세요.
  USB 웹캠이면 --camera 1 (또는 2) 처럼 번호를 바꿔 보세요."""


def open_camera(index, width=640, height=480):
    """cv2.VideoCapture (macOS 는 AVFoundation). 실패하면 None"""
    import sys
    import cv2
    api = cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else cv2.CAP_ANY
    cap = cv2.VideoCapture(index, api)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    for _ in range(40):                          # 처음 몇 장은 비어 있을 수 있음
        ok, frame = cap.read()
        if ok and frame is not None:
            return cap
        time.sleep(0.05)
    cap.release()
    return None
