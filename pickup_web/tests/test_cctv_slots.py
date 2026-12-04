"""CCTV 칸 판단 테스트 (cctv/slots.py · clipper.py · common.py) — 카메라 · mediapipe 없음

이미지는 코드로 만듦 (실제 사람 사진 없음): 빈 칸(책상 + 테이프), 상자 있음, 사람이 가림(가짜 관절), 조명 조금 바뀜
실행: cd pickup_web && python3 -m pytest tests/test_cctv_slots.py -v   (numpy · Pillow 만 필요)
"""
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

import isolate_env  # noqa: E402,F401
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np  # noqa: E402

from cctv import common  # noqa: E402
from cctv.clipper import RingBuffer, encode_mp4, find_ffmpeg  # noqa: E402
from cctv.slots import SlotJudge, SlotWatcher, diff_ratio, occluded  # noqa: E402

W, H = 640, 480
RECT1, RECT2 = [60, 250, 200, 160], [380, 250, 200, 160]


def desk(seed=0, light=0):
    """책상 (나뭇결 같은 잡음) + 두 칸 테이프 — BGR uint8"""
    rng = np.random.default_rng(seed)
    img = np.full((H, W, 3), (150, 170, 190), np.int16)
    img += (np.sin(np.arange(W) / 9.0) * 8).astype(np.int16)[None, :, None]
    img += rng.integers(-6, 7, (H, W, 3), dtype=np.int16)                   # 카메라 잡음
    for x, y, w, h in (RECT1, RECT2):
        img[y:y + 4, x:x + w] = img[y + h - 4:y + h, x:x + w] = (30, 200, 230)   # 노란 테이프
        img[y:y + h, x:x + 4] = img[y:y + h, x + w - 4:x + w] = (30, 200, 230)
    return np.clip(img + light, 0, 255).astype(np.uint8)


def with_box(img, rect, color=(60, 90, 200), frac=0.75):
    out = img.copy()
    x, y, w, h = rect
    bw, bh = int(w * frac), int(h * frac)
    x0, y0 = x + (w - bw) // 2, y + (h - bh) // 2
    out[y0:y0 + bh, x0:x0 + bw] = color
    out[y0:y0 + 6, x0:x0 + bw] = (40, 60, 150)                               # 상자 테두리
    return out


def with_arm(img, rect):
    """사람 팔이 칸 위를 지나감 (살색 띠) — 가림 상황의 화면"""
    out = img.copy()
    x, y, w, h = rect
    out[y + h // 3:y + h // 3 + 50, max(0, x - 120):x + w // 2] = (120, 150, 200)
    return out


def person_at(x, y):
    """33 관절 중 손목(15)만 (x, y), 나머지는 화면 밖 위쪽 — visibility 1"""
    joints = [(320.0, 20.0, 1.0)] * 33
    joints[15] = (float(x), float(y), 1.0)
    return [joints]


CFG = {**common.DEFAULTS, "slots": [{"slot": 1, "rect": RECT1}, {"slot": 2, "rect": RECT2}]}


class DiffTest(unittest.TestCase):
    def setUp(self):
        self.base = desk(0)
        self.judge = SlotJudge(CFG, self.base)

    def test_empty_slot_is_empty_even_with_new_noise(self):
        filled, ratio = self.judge.judge(desk(seed=7), 1)
        self.assertFalse(filled)
        self.assertLess(ratio, 0.05)

    def test_box_is_filled(self):
        img = with_box(desk(3), RECT1)
        f1, r1 = self.judge.judge(img, 1)
        f2, r2 = self.judge.judge(img, 2)
        self.assertTrue(f1)
        self.assertGreater(r1, 0.30)
        self.assertFalse(f2)                                                   # 다른 칸은 그대로

    def test_small_object_below_threshold(self):
        filled, ratio = self.judge.judge(with_box(desk(4), RECT2, frac=0.3), 2)   # 작은 물건 (9%)
        self.assertFalse(filled)
        self.assertLess(ratio, 0.30)

    def test_slight_light_change_ok_big_change_needs_rebase(self):
        self.assertFalse(self.judge.judge(desk(5, light=15), 1)[0])            # 조금 밝아짐 → 그대로 빈 칸
        self.assertTrue(self.judge.judge(desk(5, light=60), 1)[0])             # 많이 바뀜 → 기준 사진을 다시 (README)

    def test_mask_rect_option(self):
        cfg = {**CFG, "mask_rects": [[60, 250, 200, 160]]}                    # 1번 칸 전체를 빼면 항상 0
        j = SlotJudge(cfg, self.base)
        self.assertEqual(j.judge(with_box(desk(1), RECT1), 1)[1], 0.0)

    def test_size_mismatch_raises(self):
        with self.assertRaises(ValueError):
            diff_ratio(np.zeros((10, 10, 3), np.uint8), np.zeros((12, 10, 3), np.uint8))


class OcclusionTest(unittest.TestCase):
    def test_joint_inside_or_near_roi(self):
        self.assertTrue(occluded(RECT1, person_at(100, 300)))
        self.assertTrue(occluded(RECT1, person_at(RECT1[0] - 10, 300)))       # 여유 20px 안
        self.assertFalse(occluded(RECT1, person_at(RECT1[0] - 40, 300)))
        self.assertFalse(occluded(RECT1, []))
        low_vis = [[(100.0, 300.0, 0.1)] * 33]
        self.assertFalse(occluded(RECT1, low_vis))                             # 잘 안 보이는 관절은 무시


class WatcherTest(unittest.TestCase):
    def test_needs_stable_1_5s(self):
        w = SlotWatcher(1, 1.5)
        self.assertIsNone(w.update(0.0, True, False))
        self.assertIsNone(w.update(1.4, True, False))
        self.assertEqual(w.update(1.5, True, False), ("slot_filled", 0.0))
        self.assertIsNone(w.update(2.0, True, False))                           # 같은 상태는 한 번만
        self.assertIsNone(w.update(3.0, False, False))
        self.assertIsNone(w.update(4.0, True, False))                           # 1초 깜빡임은 무시
        self.assertIsNone(w.update(6.0, True, False))

    def test_occlusion_holds_then_restarts_count(self):
        w = SlotWatcher(1, 1.5)
        w.update(0.0, True, False)
        w.update(2.0, True, False)
        self.assertEqual(w.reported, True)
        for t in (3.0, 4.0, 5.0, 6.0):                                          # 가린 동안 '비었음'으로 보여도 보류
            self.assertIsNone(w.update(t, False, True))
        self.assertTrue(w.blocked)
        self.assertIsNone(w.update(6.5, False, False))                          # 비켜난 뒤 다시 셈
        self.assertIsNone(w.update(7.9, False, False))
        self.assertEqual(w.update(8.0, False, False), ("slot_empty", 6.5))
        self.assertEqual(w.resend(), "slot_empty")


class JudgeStepTest(unittest.TestCase):
    """SlotJudge.step: 화면 + 가짜 관절 → 이벤트 (정상 놓기 / 가린 채 집어 감 / 지나가는 사람)"""

    def run_frames(self, judge, frames):
        out = []
        for t, img, persons in frames:
            out += [(k, n, round(tt, 2)) for k, n, tt in judge.step(img, persons, t)]
        return out

    def test_place_then_take_while_occluded(self):
        base = desk(0)
        j = SlotJudge(CFG, base)
        empty, box = desk(1), with_box(desk(2), RECT1)
        hand = person_at(150, 320)
        frames = [(t / 10, empty, []) for t in range(0, 20)]                      # 0~2초 빈 칸 (처음 상태 보고)
        frames += [(2 + t / 10, with_arm(box, RECT1), hand) for t in range(0, 10)]  # 놓는 중 (가림)
        frames += [(3 + t / 10, box, []) for t in range(0, 20)]                   # 놓고 비켜남
        frames += [(5 + t / 10, with_arm(empty, RECT1), hand) for t in range(0, 10)]  # 집어 가는 중 (가림)
        frames += [(6 + t / 10, empty, []) for t in range(0, 20)]
        ev = self.run_frames(j, frames)
        self.assertEqual(ev, [("slot_empty", 1, 0.0), ("slot_empty", 2, 0.0),
                              ("slot_filled", 1, 3.0), ("slot_empty", 1, 6.0)])

    def test_passerby_not_touching_slots(self):
        j = SlotJudge(CFG, desk(0))
        frames = [(t / 10, desk(t), []) for t in range(0, 20)]
        frames += [(2 + t / 10, desk(t), person_at(320, 100)) for t in range(0, 30)]   # 칸 위쪽을 지나감
        ev = self.run_frames(j, frames)
        self.assertEqual([e[0] for e in ev], ["slot_empty", "slot_empty"])          # 처음 상태 보고뿐


class RoiFileTest(unittest.TestCase):
    def test_save_and_load(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "cctv" / "roi.json"
            common.save_roi({2: RECT2, 1: RECT1}, (W, H), {"fill_ratio": 0.25}, path=path)
            cfg = common.load_roi(path)
            self.assertEqual([s["slot"] for s in cfg["slots"]], [1, 2])
            self.assertEqual(cfg["slots"][0]["rect"], RECT1)
            self.assertEqual(cfg["fill_ratio"], 0.25)
            self.assertEqual(cfg["stable_sec"], 1.5)
            self.assertEqual(json.loads(path.read_text())["frame_size"], [W, H])

    def test_token_from_env(self):
        old = os.environ.get("PICKUP_CCTV_TOKEN")
        os.environ["PICKUP_CCTV_TOKEN"] = "abc"
        try:
            self.assertEqual(common.read_token(), "abc")
        finally:
            if old is None:
                os.environ.pop("PICKUP_CCTV_TOKEN")
            else:
                os.environ["PICKUP_CCTV_TOKEN"] = old


def jpeg_frame(i):
    from PIL import Image
    img = Image.fromarray(with_box(desk(i), RECT1)[:, :, ::-1])
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=70)
    return buf.getvalue()


class ClipTest(unittest.TestCase):
    def test_ring_buffer_keeps_recent_only(self):
        rb = RingBuffer(seconds=5)
        for t in range(20):
            rb.add(float(t), b"%d" % t)
        self.assertEqual([t for t, _ in rb.segment(0, 100)], [14.0, 15.0, 16.0, 17.0, 18.0, 19.0])
        self.assertEqual(rb.nearest(16.4), b"16")
        self.assertEqual([t for t, _ in rb.segment(15, 17)], [15.0, 16.0, 17.0])

    @unittest.skipUnless(find_ffmpeg(), "ffmpeg 없음")
    def test_mp4_is_h264_yuv420p(self):
        import subprocess
        frames = [(i / 10, jpeg_frame(i)) for i in range(20)]
        mp4 = encode_mp4(frames)
        self.assertEqual(mp4[4:8], b"ftyp")
        probe = Path(find_ffmpeg()).with_name("ffprobe")
        if probe.exists():
            with tempfile.NamedTemporaryFile(suffix=".mp4") as f:
                f.write(mp4)
                f.flush()
                out = subprocess.run([str(probe), "-v", "error", "-show_entries", "stream=codec_name,pix_fmt,nb_frames",
                                      "-of", "csv=p=0", f.name], capture_output=True, text=True).stdout.strip()
            self.assertTrue(out.startswith("h264,yuv420p"), out)


if __name__ == "__main__":
    unittest.main()
