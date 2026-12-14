"""사람 찾기 카메라 구성 (E35). 자리 · 방향 · 렌즈와 그림 변환만 있고 numpy 만 쓴다. 좌표: 몸 = X 앞 Y 왼쪽 Z 위, 광학 = X 오른쪽 Y 아래 Z 앞.
모든 앞쪽 카메라는 원래 앞 카메라와 같은 자리 (0.32, 0, 0.06), 아래로 18도. 어안은 몸 위 (0.10, 0, 0.22) 에서 하늘을 본다 (전방위 240도 = 수평선 아래 30도까지)."""
import math
import numpy as np

AT, DOWN, TOP = (0.32, 0.0, 0.06), 18.0, (0.10, 0.0, 0.22); O = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)      # O: 광학 → 몸 (정면, 수평)


def turn(yaw, down=DOWN):
    """앞을 보는 카메라를 yaw 도 (왼쪽 +) 돌리고 down 도 숙인 광학 → 몸 회전"""
    a, b = math.radians(yaw), math.radians(down); return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]) @ np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]]) @ O


UP = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float)           # 어안: 광학 Z = 하늘. 그림 아래쪽 = 로봇 앞


class Cam:
    """name, R (광학 → 몸), at (몸 좌표 자리), 그림 w × h, fov. fish = 등거리 어안 (각도 = 중심에서의 거리에 비례)"""
    def __init__(s, name, R=None, at=AT, w=320, h=240, fov=120.0, fish=False): s.name, s.R, s.at, s.w, s.h, s.fov, s.fish = name, np.eye(3) if R is None else R, at, w, h, fov, fish; s.f = h / 2 / math.radians(fov / 2) if fish else w / 2 / math.tan(math.radians(fov / 2)); s.cx, s.cy = w / 2, h / 2

    def project(s, d):
        """몸 좌표 방향 (N, 3) → 그림 u, v 와 보이는지"""
        p = np.asarray(d, float) @ s.R; n = np.linalg.norm(p, axis=-1)
        if s.fish: r = np.hypot(p[..., 0], p[..., 1]); th = np.arctan2(r, p[..., 2]); k = s.f * th / np.maximum(r, 1e-9); ok = th < math.radians(s.fov / 2)
        else: ok = p[..., 2] > 1e-3 * n; k = s.f / np.where(ok, p[..., 2], 1.0)
        u, v = s.cx + p[..., 0] * k, s.cy + p[..., 1] * k; return u, v, ok & (u >= 0) & (u < s.w) & (v >= 0) & (v < s.h)

    def rays(s, u, v):
        """그림 점 → 몸 좌표 단위 방향"""
        x, y = (np.asarray(u, float) - s.cx), (np.asarray(v, float) - s.cy)
        if s.fish: r = np.hypot(x, y); th = r / s.f; q = np.sin(th) / np.maximum(r, 1e-9); p = np.stack([x * q, y * q, np.cos(th)], -1)
        else: p = np.stack([x / s.f, y / s.f, np.ones_like(x)], -1); p /= np.linalg.norm(p, axis=-1, keepdims=True)
        return p @ s.R.T


def lut(src, dst):
    """dst 그림의 칸마다 src 의 어느 자리를 볼지 (cv2.remap 용 float32 두 장, 없는 곳 -1) 와, src 깊이 → dst 깊이 (Z) 비율. 두 카메라 자리가 같다고 본다 (어안 높이 차 0.16 m 는 무시)"""
    v, u = np.mgrid[:dst.h, :dst.w] + .5; d = dst.rays(u, v); a, b, ok = src.project(d); cz = d @ dst.R[:, 2]; sz = np.ones_like(cz) if src.fish else d @ src.R[:, 2]
    return np.where(ok, a - .5, -1).astype(np.float32), np.where(ok, b - .5, -1).astype(np.float32), np.where(ok, cz / np.where(ok, sz, 1), np.nan).astype(np.float32)


FRONT = Cam("front", turn(0)); LEFT, RIGHT = Cam("left", turn(50)), Cam("right", turn(-50)); FISH = Cam("fish", UP, TOP, 640, 640, 240.0, True)
VIEWS = [Cam("v_front", turn(0, 10), TOP), Cam("v_left", turn(120, 10), TOP), Cam("v_right", turn(-120, 10), TOP)]          # C2: 어안을 편 세 장 (120도씩 = 360도)
