"""--wall-mode one_side: 한쪽 벽만 따라가기 (t1_nodes.py planner 가 쓴다).
로봇이 갈 수 있는 빈 곳 (벽에서 0.5 m 넘게) 의 테두리를 한 방향으로 따라가면, 벽이 늘 같은 쪽에 있다 (왼손 / 오른손 법칙).
좁은 문 (폭 1.6 m 아래) 안쪽은 '방' 으로 떼어 테두리에 넣지 않고, 문 안 0.7 m 까지만 들어가 둘러본다 (door peek)."""
import math
import cv2, numpy as np

EDGE, LANE = 0.5, 0.8          # 테두리로 쓰는 여유, 실제로 다니고 싶은 벽과의 거리 [m]


class Walls:
    def __init__(self, grid, ox, oy, res, box, p, side):
        """grid: 지도 (90 이상 = 벽). p: 로봇 (x, y). side: +1 왼쪽 벽, -1 오른쪽 벽"""
        self.res, self.ox, self.oy = res, ox, oy; free = (grid >= 0) & (grid < 90); self.d = cv2.distanceTransform((grid < 90).astype(np.uint8), cv2.DIST_L2, 5) * res; h, w = grid.shape
        self.new = free & (self.d > 0.6) & (cv2.dilate((grid < 0).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)          # 모르는 곳과 닿은 빈칸 (frontier)
        yy, xx = np.mgrid[:h, :w]; X, Y = ox + (xx + .5) * res, oy + (yy + .5) * res; self.inside = (X > box[0] - .4) & (X < box[1] + .4) & (Y > box[2] - .4) & (Y < box[3] + .4)
        R5 = self._mine(free & (self.d > EDGE) & self.inside, p); k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (int(2 * (LANE - EDGE) / res) + 3,) * 2); R8 = R5 & (self.d > LANE); n, L = cv2.connectedComponents(R8.astype(np.uint8), connectivity=8)
        big = np.zeros_like(R8)          # 문으로 갈라진 덩어리 가운데 로봇이 있는 (가장 가까운) 것과 아주 큰 것만 따라 돈다
        if n > 1:
            size = np.bincount(L.ravel()); size[0] = 0; grow = np.bincount(L[(cv2.dilate((self.new & self.inside).astype(np.uint8), np.ones((15, 15), np.uint8)) > 0)], minlength=n); i, j = self.ij(p); near = cv2.distanceTransform((~R8).astype(np.uint8), cv2.DIST_L2, 5); a = np.argwhere(R8); me = L[tuple(a[np.hypot(a[:, 0] - i, a[:, 1] - j).argmin()])]; big = np.isin(L, [q for q in range(1, n) if q == me or size[q] * res * res > 6 or (grow[q] > 20 and size[q] * res * res > 1.5)])          # 모르는 곳으로 열린 덩어리는 방이 아니라 이어지는 통로일 수 있다
        self.R = (cv2.dilate(big.astype(np.uint8), k) > 0) & R5; self.rooms = []
        n, L = cv2.connectedComponents((R5 & ~self.R).astype(np.uint8), connectivity=8); nb, B = cv2.connectedComponents(self.R.astype(np.uint8), connectivity=8); B = cv2.dilate(B.astype(np.uint16), np.ones((3, 3), np.uint8))
        for q in range(1, n):          # 큰 공간 둘을 잇는 좁은 길목은 통로로 이어 붙인다
            if len(set(np.unique(B[L == q])) - {0}) > 1: self.R |= L == q
        n, L, S, C = cv2.connectedComponentsWithStats((R5 & ~self.R).astype(np.uint8), connectivity=8); ring = cv2.dilate(self.R.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        for q in range(1, n):
            if S[q, 4] * res * res < 1.0: continue
            m = L == q; door = np.argwhere(m & ring)
            if len(door): c = door.mean(0); a = np.argwhere(m); e = np.hypot(*(a - c).T) * res; t = a[np.abs(e - 0.7).argmin()]; self.rooms.append(dict(door=self.xy(c), peek=self.xy(t), mask=m, area=S[q, 4] * res * res))
        # cv2 는 바깥 테두리와 안쪽 구멍의 테두리를 서로 반대로 돌려준다 → 빈 곳이 늘 같은 쪽에 온다. y 가 위로 가는 지도에서 벽이 오른쪽인 방향이 배열 순서인지는 넓이 부호로 맞춘다
        cs, H = cv2.findContours(self.R.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE); self.loops = []
        for c, t in zip(cs, H[0] if H is not None else []):
            q = np.stack([ox + (c[:, 0, 0] + .5) * res, oy + (c[:, 0, 1] + .5) * res], 1); x, y = q.T; ccw = np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y) > 0; outer = t[3] < 0
            if ccw == outer: q = q[::-1]          # 벽이 왼쪽: 바깥 테두리는 시계 방향, 구멍 (섬) 은 반시계 방향으로 돈다
            if side < 0: q = q[::-1]
            s = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]; self.loops.append((q, s))

    def ij(self, p): return int((p[1] - self.oy) / self.res), int((p[0] - self.ox) / self.res)
    def xy(self, c): return float(self.ox + (c[1] + .5) * self.res), float(self.oy + (c[0] + .5) * self.res)

    def _mine(self, m, p):
        n, L = cv2.connectedComponents(m.astype(np.uint8), connectivity=8)
        if n < 2: return m
        a = np.argwhere(m); i, j = self.ij(p); return L == L[tuple(a[np.hypot(a[:, 0] - i, a[:, 1] - j).argmin()])]

    def nearest(self, p, yaw=None, side=1, least=12.0):
        """p 에서 가장 가까운 테두리 (번호, 칸). 둘레 12 m 아래 (기둥, 의자 하나) 는 따라 돌지 않는다. yaw 를 주면 벽이 있어야 할 쪽에 가산점"""
        best = None
        for k, (q, s) in enumerate(self.loops):
            if s[-1] < least: continue
            e = np.hypot(q[:, 0] - p[0], q[:, 1] - p[1])
            if yaw is not None: e = e + 1.0 * (side * np.sin(np.arctan2(q[:, 1] - p[1], q[:, 0] - p[0]) - yaw) < 0)
            i = int(e.argmin())
            if best is None or e[i] < best[0]: best = (float(e[i]), k, i)
        return best and best[1:]

    def ahead(self, loop, i, far):
        """테두리를 따라 far m 앞의 점을 벽에서 0.8 m 되게 조금 옮긴 것"""
        q, s = self.loops[loop]; t = (s[i] + far) % s[-1]; p = q[min(len(q) - 1, int(np.searchsorted(s, t)))]; r = int(0.5 / self.res); a, b = self.ij(p); y0, x0 = max(0, a - r), max(0, b - r); D = np.where(self.R[y0:a + r + 1, x0:b + r + 1], np.minimum(self.d[y0:a + r + 1, x0:b + r + 1], LANE), 0)
        ii, jj = np.mgrid[:D.shape[0], :D.shape[1]]; c = D - 0.15 * np.hypot(ii + y0 - a, jj + x0 - b) * self.res; u = np.unravel_index(c.argmax(), c.shape); return self.xy((u[0] + y0, u[1] + x0))

    def open_at(self, p, r=0.8):
        """그 둘레가 아직 모르는 곳으로 열려 있나 (지도가 자라는 중에는 테두리가 벽이 아니라 여기서 끝난다)"""
        a, b = self.ij(p); k = int(r / self.res); return int((self.new & self.inside)[max(0, a - k):a + k + 1, max(0, b - k):b + k + 1].sum()) >= 6

    def lane(self, loop, i, back=2.0, far=12.0):
        """지금 따라가는 벽의 띠 (앞 12 m, 뒤 2 m) 만 True"""
        q, s = self.loops[loop]; m = np.zeros(self.R.shape, np.uint8); u = (s - s[i] + back) % s[-1]
        for p in q[u < back + far][::3]: a, b = self.ij(p); cv2.circle(m, (b, a), int(0.45 / self.res), 1, -1)
        return (m > 0) & (self.d > 0.45)
