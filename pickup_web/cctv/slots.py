"""칸 판단 (모델 없음): 칸 ROI 를 빈 칸 기준 사진과 비교 + 사람 가림 + 안정화. numpy 만 씀 (테스트 가능)

  diff_ratio      ROI 안에서 색 · 밝기 차이가 pixel_threshold 이상인 픽셀 비율 (4x4 평균으로 잡음을 줄임)
  occluded        사람 관절(어깨 · 손목 · 엉덩이)이 ROI(+여유) 안에 있는지
  SlotWatcher     가림 중에는 판단 보류, 가림이 끝난 뒤 stable_sec 동안 같은 상태여야 바뀐 것으로 보고 이벤트
"""
import numpy as np

# MediaPipe Pose 33 관절 번호: 어깨 11 · 12, 손목 15 · 16, 엉덩이 23 · 24 (손가락 17~22 도 손 근처라 같이 봄)
OCCLUDE_JOINTS = (11, 12, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24)
MIN_VISIBILITY = 0.3


def _block_mean(img, k=4):
    h, w = img.shape[:2]
    h, w = h - h % k, w - w % k
    if h == 0 or w == 0:
        return img.astype(np.float32)
    a = img[:h, :w].astype(np.float32)
    return a.reshape(h // k, k, w // k, k, -1).mean(axis=(1, 3))


def crop(frame, rect):
    x, y, w, h = rect
    H, W = frame.shape[:2]
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(W, x + w), min(H, y + h)
    return frame[y0:y1, x0:x1]


def diff_ratio(cur, base, pixel_threshold=35, mask=None):
    """같은 크기 BGR 두 장 → 바뀐 픽셀 비율 (0~1). mask: True = 판단에서 뺄 픽셀 (같은 크기 bool)"""
    if cur.shape != base.shape or cur.size == 0:
        raise ValueError(f"크기가 달라요 {cur.shape} vs {base.shape}")
    d = np.abs(_block_mean(cur) - _block_mean(base)).max(axis=2)
    changed = d >= pixel_threshold
    if mask is not None:
        keep = ~_block_mean(mask[..., None].astype(np.uint8))[..., 0].astype(bool)
        if keep.sum() == 0:
            return 0.0
        return float(changed[keep].mean())
    return float(changed.mean())


def occluded(rect, persons, margin=20):
    """persons: [[(x_px, y_px, visibility), ... 33개], ...]. 관절이 ROI(+margin) 안이면 True"""
    x, y, w, h = rect
    x0, y0, x1, y1 = x - margin, y - margin, x + w + margin, y + h + margin
    for joints in persons or []:
        for i in OCCLUDE_JOINTS:
            if i < len(joints):
                px, py, vis = joints[i]
                if vis >= MIN_VISIBILITY and x0 <= px <= x1 and y0 <= py <= y1:
                    return True
    return False


class SlotWatcher:
    """칸 하나의 '있음/없음' 을 안정화. update() 가 바뀐 상태를 알릴 때만 ("slot_filled"|"slot_empty", 바뀐 시각)"""

    def __init__(self, slot, stable_sec=1.5):
        self.slot = slot
        self.stable_sec = stable_sec
        self.reported = None          # 웹에 마지막으로 알린 상태 (None = 아직)
        self.candidate = None
        self.since = None             # candidate 가 (가림 없이) 계속된 시작 시각
        self.blocked = False
        self.raw = None               # 마지막 원시 판단 (화면 표시용)
        self.ratio = 0.0

    def update(self, now, filled, is_occluded):
        self.raw = filled
        if is_occluded:               # 가림: 판단 보류 (비켜난 뒤 처음부터 다시 셈)
            self.blocked = True
            self.candidate, self.since = None, None
            return None
        self.blocked = False
        if filled != self.candidate:
            self.candidate, self.since = filled, now
        if self.candidate != self.reported and now - self.since >= self.stable_sec:
            self.reported = self.candidate
            return ("slot_filled" if self.reported else "slot_empty", self.since)
        return None

    def resend(self):
        """웹 재연결 때 지금 상태를 다시 보냄"""
        if self.reported is None:
            return None
        return "slot_filled" if self.reported else "slot_empty"


class SlotJudge:
    """roi 설정 + 빈 칸 기준 사진 → 칸별 판단기"""

    def __init__(self, cfg, base_frame):
        self.cfg = cfg
        self.base_frame = base_frame
        self.thr = cfg["pixel_threshold"]
        self.fill = cfg["fill_ratio"]
        if cfg.get("method", "diff") != "diff":
            print(f"[cctv] 칸 판단 method={cfg['method']} 은 아직 없음 → diff 로 동작")
        self.rects = {s["slot"]: s["rect"] for s in cfg["slots"]}
        self.base = {n: crop(base_frame, r).copy() for n, r in self.rects.items()}
        self.masks = {}
        mrects = cfg.get("mask_rects") or []
        for n, (x, y, w, h) in self.rects.items():
            if mrects:
                m = np.zeros(self.base[n].shape[:2], bool)
                for mx, my, mw, mh in mrects:
                    m[max(0, my - y):max(0, my - y + mh), max(0, mx - x):max(0, mx - x + mw)] = True
                self.masks[n] = m
        self.watchers = {n: SlotWatcher(n, cfg["stable_sec"]) for n in self.rects}

    def judge(self, frame, n):
        """(있음?, 비율)"""
        r = diff_ratio(crop(frame, self.rects[n]), self.base[n], self.thr, self.masks.get(n))
        return r >= self.fill, r

    def step(self, frame, persons, now):
        """모든 칸 판단 → 이벤트 [(type, slot, t), ...]"""
        events = []
        for n, w in self.watchers.items():
            filled, ratio = self.judge(frame, n)
            w.ratio = ratio
            occ = occluded(self.rects[n], persons, self.cfg["occlusion_margin"])
            ev = w.update(now, filled, occ)
            if ev:
                events.append((ev[0], n, ev[1]))
        return events
