"""사람 감지: MediaPipe Tasks PoseLandmarker (CPU, VIDEO 모드). mediapipe 는 이 파일에서만 import

mediapipe 1.x 는 예전 mp.solutions.pose 가 없고 Tasks API 만 있음. 모델 파일(pose_landmarker_lite.task)은 따로 받음
(cctv/README.md). 얼굴 인식은 하지 않음 — 관절 좌표만 씀
"""
from .common import MODEL_FILE, MODEL_URL


class PoseDetector:
    def __init__(self, model_path=MODEL_FILE, num_poses=2, min_conf=0.5):
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions
        from mediapipe.tasks.python.vision import PoseLandmarker, PoseLandmarkerOptions, RunningMode
        from pathlib import Path
        if not Path(model_path).exists():
            raise FileNotFoundError(f"모델 파일이 없어요: {model_path}\n  받기: curl -L -o {model_path} {MODEL_URL}")
        self.mp = mp
        opts = PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(model_path), delegate=BaseOptions.Delegate.CPU),
            running_mode=RunningMode.VIDEO, num_poses=num_poses,
            min_pose_detection_confidence=min_conf, min_pose_presence_confidence=min_conf, min_tracking_confidence=min_conf)
        self.lm = PoseLandmarker.create_from_options(opts)
        self.last_ms = -1

    def detect(self, frame_bgr, t_sec):
        """→ [[(x_px, y_px, visibility) × 33], ...] (사람마다)"""
        h, w = frame_bgr.shape[:2]
        rgb = frame_bgr[:, :, ::-1].copy()
        ms = max(int(t_sec * 1000), self.last_ms + 1)     # VIDEO 모드는 시각이 계속 늘어나야 함
        self.last_ms = ms
        res = self.lm.detect_for_video(self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb), ms)
        out = []
        for person in res.pose_landmarks or []:
            out.append([(p.x * w, p.y * h, p.visibility if p.visibility is not None else 1.0) for p in person])
        return out

    def close(self):
        self.lm.close()


# 화면 표시용 뼈대 (관절 번호 쌍)
SKELETON = ((11, 12), (11, 13), (13, 15), (12, 14), (14, 16), (11, 23), (12, 24), (23, 24),
            (23, 25), (25, 27), (24, 26), (26, 28))
