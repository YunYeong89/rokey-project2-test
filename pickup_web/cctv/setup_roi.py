"""칸 ROI 설정 + 빈 칸 기준 사진 (다시 실행하면 다시 설정)

    cd pickup_web
    cctv/.venv/bin/python -m cctv.setup_roi                 # 맥북 내장 카메라 (--camera 1 = USB 웹캠 등)
    cctv/.venv/bin/python -m cctv.setup_roi --rebase        # 칸은 그대로, 빈 칸 기준 사진만 다시 (조명이 바뀌었을 때)
    cctv/.venv/bin/python -m cctv.setup_roi --rects "60,250,200,160;380,250,200,160"   # 창 없이 숫자로

창에서:
    마우스로 드래그 → 1번 칸(왼쪽), 이어서 한 번 더 드래그 → 2번 칸(오른쪽)
    1 / 2   그 칸을 다시 그리기          r  모두 지우기
    s 또는 Enter   저장: 두 칸을 모두 비운 상태에서 누르기 (지금 화면이 빈 칸 기준 사진이 됨)
    q 또는 Esc     저장하지 않고 끝내기

저장: RUNTIME/cctv/roi.json (칸 사각형 · 판단 기준값) + RUNTIME/cctv/empty_base.png (기준 사진, 640x480)
"""
import argparse
import sys
import time

import numpy as np

from .common import BASE_FILE, CAMERA_HELP, ROI_FILE, load_roi, open_camera, save_roi

SLOTS = (1, 2)
COLORS = {1: (0, 200, 255), 2: (255, 160, 0)}


def grab_base(cap, size, n=7):
    """기준 사진: 몇 장의 중앙값 (카메라 잡음 줄이기)"""
    import cv2
    frames = []
    for _ in range(n * 3):
        ok, f = cap.read()
        if ok and f is not None:
            frames.append(cv2.resize(f, size) if (f.shape[1], f.shape[0]) != size else f)
        if len(frames) >= n:
            break
        time.sleep(0.05)
    if not frames:
        raise RuntimeError("카메라 프레임을 못 읽었어요")
    return np.median(np.stack(frames), axis=0).astype(np.uint8)


def parse_rects(text):
    rects = {}
    for n, part in zip(SLOTS, text.split(";")):
        x, y, w, h = (int(float(v)) for v in part.split(","))
        rects[n] = (x, y, w, h)
    if len(rects) != len(SLOTS):
        raise SystemExit("--rects 는 '1번 x,y,w,h;2번 x,y,w,h'")
    return rects


def save(rects, base, size):
    import cv2
    BASE_FILE.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(BASE_FILE), base)
    extra = {}
    try:                                 # 예전에 바꿔 둔 기준값 (pixel_threshold 등)은 그대로
        old = load_roi()
        extra = {k: v for k, v in old.items() if k not in ("slots", "frame_size", "version", "saved_at")}
    except (FileNotFoundError, ValueError):
        pass
    cfg = save_roi(rects, size, extra)
    print(f"[cctv] 저장: {ROI_FILE}\n        기준 사진: {BASE_FILE}")
    for s in cfg["slots"]:
        print(f"        {s['slot']}번 칸 x,y,w,h = {s['rect']}")


def main():
    ap = argparse.ArgumentParser(description="픽업대 칸 ROI · 빈 칸 기준 사진 설정")
    ap.add_argument("--camera", type=int, default=0, help="카메라 번호 (맥북 내장 0, USB 웹캠은 1 · 2)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--image", help="카메라 대신 이 사진으로 (시험용). 기준 사진도 이 사진")
    ap.add_argument("--rects", help="창 없이: '1번 x,y,w,h;2번 x,y,w,h' (기준 사진은 지금 화면)")
    ap.add_argument("--rebase", action="store_true", help="칸은 그대로 두고 빈 칸 기준 사진만 다시 찍기")
    args = ap.parse_args()
    import cv2
    size = (args.width, args.height)

    cap = None
    if args.image:
        still = cv2.imread(args.image)
        if still is None:
            sys.exit(f"사진을 못 읽었어요: {args.image}")
        still = cv2.resize(still, size)
    else:
        cap = open_camera(args.camera, *size)
        if cap is None:
            sys.exit(CAMERA_HELP.format(camera=args.camera))

    def base_now():
        return still.copy() if cap is None else grab_base(cap, size)

    if args.rebase or args.rects:
        if args.rebase:
            try:
                rects = {s["slot"]: tuple(s["rect"]) for s in load_roi()["slots"]}
            except FileNotFoundError:
                sys.exit("칸 설정이 아직 없어요. --rebase 없이 먼저 실행하세요")
        else:
            rects = parse_rects(args.rects)
        if cap is not None:
            print("[cctv] 2초 뒤 빈 칸 기준 사진을 찍어요 — 칸을 비우고 화면 밖으로 비켜 주세요")
            time.sleep(2)
        save(rects, base_now(), size)
        return

    rects, cur, drag = {}, 1, {"p0": None, "p1": None}

    def on_mouse(ev, x, y, flags, _):
        nonlocal cur
        if ev == cv2.EVENT_LBUTTONDOWN:
            drag["p0"] = drag["p1"] = (x, y)
        elif ev == cv2.EVENT_MOUSEMOVE and drag["p0"]:
            drag["p1"] = (x, y)
        elif ev == cv2.EVENT_LBUTTONUP and drag["p0"]:
            (x0, y0), (x1, y1) = drag["p0"], (x, y)
            drag["p0"] = drag["p1"] = None
            r = (min(x0, x1), min(y0, y1), abs(x1 - x0), abs(y1 - y0))
            if r[2] >= 16 and r[3] >= 16:
                rects[cur] = r
                missing = [n for n in SLOTS if n not in rects]
                cur = missing[0] if missing else cur

    win = "ROI setup - drag slot 1 (left) then 2 (right) | s: save  r: reset  q: quit"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    try:
        while True:
            if cap is None:
                frame = still.copy()
            else:
                ok, frame = cap.read()
                if not ok:
                    time.sleep(0.05)
                    continue
                if (frame.shape[1], frame.shape[0]) != size:
                    frame = cv2.resize(frame, size)
            view = frame.copy()
            for n, (x, y, w, h) in rects.items():
                cv2.rectangle(view, (x, y), (x + w, y + h), COLORS[n], 2)
                cv2.putText(view, f"SLOT {n}", (x + 4, y + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, COLORS[n], 2)
            if drag["p0"]:
                cv2.rectangle(view, drag["p0"], drag["p1"], COLORS[cur], 1)
            msg = f"drawing SLOT {cur}" if len(rects) < len(SLOTS) else "empty both slots, then press s to save"
            cv2.putText(view, msg, (10, size[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            cv2.imshow(win, view)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord("q"), 27):
                print("[cctv] 저장하지 않고 끝냄")
                return
            if k in (ord("1"), ord("2")):
                cur = int(chr(k))
                rects.pop(cur, None)
            elif k == ord("r"):
                rects.clear()
                cur = 1
            elif k in (ord("s"), 13):
                if len(rects) < len(SLOTS):
                    print("[cctv] 두 칸을 모두 그린 뒤 저장하세요")
                    continue
                save(rects, base_now(), size)
                return
    finally:
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
