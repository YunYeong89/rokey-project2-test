"""팀원 (qownsdud) 걷는 정책을 우리 시뮬에 잇는 부분: 관측 만들기, 관절 순서, 모터 힘. 계산은 팀원의 poc/poc_02_verify_4modes.py 와 같다.

flat_sprint  48 = 선속도 3, 각속도 3, 중력 방향 3, 명령 3, 관절 위치 - 기본 12, 관절 속도 12, 지난 행동 12   (모두 크기 조정 없음, 몸 좌표)
rough_fast  235 = 위 48 + 발밑 높이 187 (앞뒤 1.6 m × 좌우 1.0 m, 10 cm 간격, 앞뒤가 먼저 변함)
정책 파일은 저장소에 넣지 않는다. 자리: ~/ares_policies (환경변수 ARES_POLICIES 로 바꿈). 꺼내는 법:
    git show origin/qownsdud_home:poc/policies/policy_flat_sprint.pt > ~/ares_policies/flat_sprint.pt      (rough_fast 도 같은 방식)
"""
import math, os
from pathlib import Path
import numpy as np

TEAM = ("flat_sprint", "rough_fast"); DIM = {"flat_sprint": 48, "rough_fast": 235}
JOINTS = [f"{leg}_{j}_joint" for j in ("hip", "thigh", "calf") for leg in ("FL", "FR", "RL", "RR")]            # 관절 종류별 (mixed_74k 는 다리별)
Q0 = np.array([0.1, -0.1, 0.1, -0.1, 0.8, 0.8, 1.0, 1.0, -1.5, -1.5, -1.5, -1.5], np.float32)
KP, KD, SCALE = 25.0, 0.5, 0.25
STALL = np.repeat([23.7, 23.7, 45.43], 4).astype(np.float32); VMAX = np.repeat([30.1, 30.1, 15.7], 4).astype(np.float32)      # 멈춤 토크 [N·m], 무부하 속도 [rad/s]
GRID = np.array([(x, y) for y in np.linspace(-0.5, 0.5, 11) for x in np.linspace(-0.8, 0.8, 17)])


def path(name): return Path(os.environ.get("ARES_POLICIES", "~/ares_policies")).expanduser() / f"{name}.pt"


def motor(target, q, qd):
    """PD 힘을 모터 곡선으로 자른다: 빨리 도는 쪽으로는 낼 수 있는 힘이 줄어든다 (Isaac Lab DCMotor). 모두 JOINTS 순서"""
    v = np.clip(qd, -2 * VMAX, 2 * VMAX)
    return np.clip(KP * (target - q) - KD * qd, np.maximum(STALL * (-1 - v / VMAX), -STALL), np.minimum(STALL * (1 - v / VMAX), STALL))


def heights(sq, pos, yaw, own):
    """발밑 높이 187개 = 몸 높이 - 바닥 높이 - 0.5 (-1 ~ 1). 자기 몸에 맞은 광선은 그 아래에서 다시 쏜다"""
    c, s = math.cos(yaw), math.sin(yaw); x0, y0, z0 = map(float, pos); out = np.empty(len(GRID), np.float32)
    for k, (dx, dy) in enumerate(GRID):
        x, y, z, g = x0 + c * dx - s * dy, y0 + s * dx + c * dy, z0 + 0.24, 0.0
        for _ in range(4):
            h = sq.raycast_closest((x, y, z), (0.0, 0.0, -1.0), 2.5)
            if not h["hit"]: break
            if str(h["collision"]).startswith(own + "/"): z = float(h["position"][2]) - 0.02; continue
            g = float(h["position"][2]); break
        out[k] = min(1.0, max(-1.0, z0 - g - 0.5))
    return out


def observe(v, w, g, cmd, q, qd, act, scan=None):
    """v, w = 몸 좌표 선속도 · 각속도, g = 몸 좌표 중력 방향, q · qd · act = JOINTS 순서"""
    o = [v, w, g, cmd, q - Q0, qd, act] + ([scan] if scan is not None else [])
    return np.concatenate(o).astype(np.float32)
