"""몸 빼기 방향 고르기 (mission_bridge.py 가 쓴다). 탐색 범위 밖이나 지도에서 벽 (90 이상) 인 쪽으로는 가지 않는다. 낮은 잔해 (90 미만) 는 걸려 있는 것이 그것일 수 있어 막지 않는다."""
import math

DIRS = ((-0.8, 0.0), (-0.6, 0.6), (-0.6, -0.6), (0.8, 0.0)); MORE = ((0.0, 0.6), (0.0, -0.6), (0.6, 0.6), (0.6, -0.6))          # 몸 기준 속도. 앞의 넷이 원래 순서, 막히면 옆과 대각선도 본다
EDGE = 0.4          # 범위에서 이만큼까지는 안으로 친다 (Nav2 지도의 울타리와 같다)


def outside(p, box): return math.hypot(max(box[0] - p[0], 0, p[0] - box[1]), max(box[2] - p[1], 0, p[1] - box[3]))


def free(grid, p, yaw, v, box, far=2.2):
    """p 에서 몸 기준 v 쪽으로 벽에 안 닿고 범위를 안 벗어나는 거리 [m]. grid = (2차원 배열, 칸 크기, 원점 x, 원점 y) 또는 None"""
    a = yaw + math.atan2(v[1], v[0]); c, s = math.cos(a), math.sin(a); o0 = outside(p, box); last = o0; d = 0.05
    while d <= far:
        q = (p[0] + c * d, p[1] + s * d); o = outside(q, box)
        if o > EDGE and o >= last: return d - 0.05          # 밖으로 나가거나, 이미 밖이면 더 멀어진다
        last = o
        if grid is not None and d > 0.15:
            g, r, ox, oy = grid
            for w in (-0.15, 0.0, 0.15):
                i, j = int((q[1] + c * w - oy) / r), int((q[0] - s * w - ox) / r)
                if 0 <= i < g.shape[0] and 0 <= j < g.shape[1] and g[i, j] >= 90: return d - 0.05
        d += 0.05
    return far


def pick(grid, p, yaw, box, k=0):
    """(vx, vy, 초). 원래 순서 (k 번째부터) 대로 보고, 몸 길이를 빼고 0.3 m 넘게 갈 수 있는 첫 방향. 없으면 가장 트인 쪽으로 조금만. 범위 밖이면 안쪽을 보는 방향부터"""
    D = [*(DIRS[(k + i) % 4] for i in range(4)), *MORE]
    if outside(p, box) > EDGE:
        q = (min(max(p[0], box[0]), box[1]), min(max(p[1], box[2]), box[3])); a = math.atan2(q[1] - p[1], q[0] - p[0]) - yaw; D.sort(key=lambda v: -math.cos(a - math.atan2(v[1], v[0])))
    F = [(v, free(grid, p, yaw, v, box) - 0.3) for v in D]
    for v, f in F:
        if f >= 0.3: return (*v, min(2.5, f / math.hypot(*v)))
    v, f = max(F, key=lambda x: x[1]); return (*v, 0.5 if f > -0.2 else 0.0)
