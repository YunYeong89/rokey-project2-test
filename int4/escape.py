"""걸린 로봇의 몸 빼기 (mission_bridge.py 가 쓴다. 따로 시험: tools/escape_test.py).

full_slam_1 에서 정찰로봇은 앞다리가 책상의 가는 금속 다리에 걸렸다. 라이다 높이에는 없는 물건이라 지도로는 피할 수 없고, 한쪽으로 2.5초씩 미는 것으로는 0.00 m 움직였다.
→ 한 방향을 조금 밀어 보고 안 움직이면 바로 다른 방향으로 바꾼다. 두 바퀴째부터는 몸을 좌우로 비틀며 민다 (걸린 다리를 빼려고). 빠져나오면 들어온 길을 되짚어 그 자리에서 떨어진다.
"""
import math
import numpy as np

wrap = lambda a: math.atan2(math.sin(a), math.cos(a))  # noqa: E731


def free_dirs(ranges, a0, da):
    """몸 기준 16방향마다 폭 0.56 m 길이 얼마나 비었나 [m] → [(길이, 각도)]"""
    R = np.array(ranges, np.float32); a = a0 + np.arange(len(R)) * da; ok = np.isfinite(R) & (R > 0.15) & (R < 4); P = np.stack((R[ok] * np.cos(a[ok]), R[ok] * np.sin(a[ok])), 1); out = []
    for t in np.arange(16) * math.pi / 8:
        u = np.array((math.cos(t), math.sin(t))); f = P @ u; hit = f[(f > 0.05) & (np.abs(P @ np.array((-u[1], u[0]))) < 0.28)]; out.append((min(float(hit.min()) if len(hit) else 4.0, 2.0) - 0.3, wrap(t)))
    return out


def back_index(way, xy, d):
    """지나온 자리 가운데 xy 에서 d 넘게 떨어진 가장 최근 것의 번호"""
    return next((i for i in range(len(way) - 1, -1, -1) if math.dist(way[i], xy) > d), 0)


def escape(pose, scan, way, send, now, sleep, alive, log=print, far=0.6, limit=60.0, retreat=1.5):
    """pose() → (x, y, yaw),  scan() → (ranges, 시작각, 간격) 또는 None,  way = [(x, y)...],  send(vx, vy, wz),  now() = 시뮬 초.
    걸린 자리에서 far 넘게 벗어나면 True. way 를 따라 retreat 만큼 더 물러난다. limit 초 안에 못 벗어나거나 alive() 가 거짓이 되면 False"""
    x0, y0, _ = pose(); t0 = now(); way = list(way); gone = lambda: math.dist(pose()[:2], (x0, y0)); k = 0  # noqa: E731
    i = back_index(way, (x0, y0), 0.8)

    def push(heading, sec, twist):
        """지도 방향 heading 으로 민다. 1.5초에 6 cm 도 못 가면 그만둔다 → 간 거리"""
        a = pose()[:2]; t = now(); last = (t, a)
        while alive() and now() - t < sec and gone() < far:
            h = heading - pose()[2]; v = 0.75; s = math.copysign(0.9, math.sin((now() - t) * 2 * math.pi / 0.9)) if twist else 0.0; send(max(-0.8, min(0.8, v * math.cos(h))), max(-0.6, min(0.6, v * math.sin(h))), s); sleep(0.05)
            if now() - last[0] > 1.5:
                if math.dist(pose()[:2], last[1]) < 0.06: break
                last = (now(), pose()[:2])
        return math.dist(pose()[:2], a)
    while alive() and now() - t0 < limit and gone() < far:
        yaw = pose()[2]; home = math.atan2(way[i][1] - pose()[1], way[i][0] - pose()[0]) if way and math.dist(way[i], pose()[:2]) > 0.2 else yaw + math.pi; s = scan()
        open_ = [a + yaw for _f, a in sorted(((f + 0.4 * math.cos(a + yaw - home), a) for f, a in free_dirs(*s)), reverse=True)] if s else []
        order = [home, *open_[:2], yaw + math.pi, yaw + math.pi / 2, yaw - math.pi / 2, yaw + 0.75 * math.pi, yaw - 0.75 * math.pi, yaw]; tried = []
        for h in order:
            if any(abs(wrap(h - q)) < 0.3 for q in tried): continue
            tried.append(h); d = push(h, 4.0, k > 0)
            if not alive() or gone() >= far or now() - t0 > limit: break
        k += 1
    send(0.0, 0.0, 0.0); ok = gone() >= far
    log(f"몸 빼기 {'성공' if ok else '실패'}: ({x0:.2f}, {y0:.2f}) 에서 {gone():.2f} m, {now() - t0:.0f}초, {k}바퀴")
    if ok and way:          # 들어온 길로 더 물러난다
        t = now()
        while alive() and i >= 0 and now() - t < 10 and gone() < retreat:
            q = way[i]; x, y, yaw = pose()
            if math.dist((x, y), q) < 0.2: i -= 1; continue
            h = math.atan2(q[1] - y, q[0] - x) - yaw; send(0.5 * math.cos(h), 0.45 * math.sin(h), 0.0); sleep(0.05)
        send(0.0, 0.0, 0.0)
    return ok
