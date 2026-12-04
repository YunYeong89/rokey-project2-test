"""경보 영상: 메모리 링 버퍼 (최근 몇 초의 JPEG 만) + 경보 때만 H.264 mp4 로 저장

평소에는 디스크에 아무것도 쓰지 않음. 웹이 alarm(alarm_id, 칸이 빈 시각)을 보내면
[빈 시각 - pre, 빈 시각 + post] 구간을 ffmpeg (libx264 -preset veryfast, yuv420p, +faststart — 브라우저 재생) 로 만듦.
ffmpeg 는 PATH (brew install ffmpeg) → 없으면 imageio-ffmpeg 의 실행 파일
"""
import collections
import os
import shutil
import subprocess
import tempfile
import threading


def find_ffmpeg():
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return None


class RingBuffer:
    """(시각, jpeg) 를 seconds 만큼만 (메모리)"""

    def __init__(self, seconds=25):
        self.seconds = seconds
        self.buf = collections.deque()
        self.lock = threading.Lock()

    def add(self, t, jpeg):
        with self.lock:
            self.buf.append((t, jpeg))
            while self.buf and t - self.buf[0][0] > self.seconds:
                self.buf.popleft()

    def segment(self, t0, t1):
        with self.lock:
            return [(t, j) for t, j in self.buf if t0 <= t <= t1]

    def nearest(self, t):
        with self.lock:
            return min(self.buf, key=lambda x: abs(x[0] - t))[1] if self.buf else None


def encode_mp4(frames, ffmpeg=None, timeout=60):
    """[(t, jpeg), ...] → mp4 바이트 (H.264). 프레임 간격의 평균으로 fps 를 정함"""
    ffmpeg = ffmpeg or find_ffmpeg()
    if not ffmpeg:
        raise RuntimeError("ffmpeg 없음 (brew install ffmpeg 또는 pip install imageio-ffmpeg)")
    if len(frames) < 2:
        raise RuntimeError("프레임이 너무 적어요")
    span = frames[-1][0] - frames[0][0]
    fps = max(1.0, min(30.0, (len(frames) - 1) / span)) if span > 0 else 10.0
    with tempfile.TemporaryDirectory(prefix="cctv_clip_") as d:   # 잠깐만 (보낸 뒤 바로 지움)
        out = os.path.join(d, "clip.mp4")
        cmd = [ffmpeg, "-hide_banner", "-loglevel", "error", "-f", "image2pipe", "-c:v", "mjpeg",
               "-framerate", f"{fps:.3f}", "-i", "-",
               "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2:out_range=tv,format=yuv420p",   # JPEG(yuvj) → 일반 yuv420p
               "-c:v", "libx264", "-preset", "veryfast",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-y", out]
        p = subprocess.run(cmd, input=b"".join(j for _, j in frames), capture_output=True, timeout=timeout)
        if p.returncode != 0 or not os.path.exists(out):
            raise RuntimeError(f"ffmpeg 실패: {p.stderr.decode(errors='replace')[-300:]}")
        with open(out, "rb") as f:
            return f.read()
