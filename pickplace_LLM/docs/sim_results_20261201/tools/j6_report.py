"""에뮬레이터 기록 → 주문별 J6 절대 각도 최소 · 최대, 한 번 이동(멈춤 사이)에서 J6 가 180° 넘게 도는 경우"""
import glob, json, os, pickle, sys
files = sys.argv[1:]
for f in files:
    r = pickle.load(open(f, "rb"))
    fr = r["frames"]
    j6 = [x["q"][5] for x in fr]
    still = [k > 0 and max(abs(a - b) for a, b in zip(fr[k]["q"], fr[k - 1]["q"])) < 0.05 for k in range(len(fr))]
    rest = [False] * len(fr)                                   # 0.5초(10프레임) 넘게 멈춘 곳
    run = 0
    for k in range(len(fr)):
        run = run + 1 if still[k] else 0
        if run >= 10:
            for m in range(k - 9, k + 1):
                rest[m] = True
    segs, start = [], None
    for k in range(len(fr)):
        if not rest[k] and start is None:
            start = max(k - 1, 0)
        if rest[k] and start is not None:
            segs.append((start, k)); start = None
    if start is not None:
        segs.append((start, len(fr) - 1))
    big = []
    for a, b in segs:
        d = j6[b] - j6[a]
        span = max(j6[a:b + 1]) - min(j6[a:b + 1])
        if abs(d) > 180 or span > 180:
            big.append(dict(t=round(fr[a]["t"], 1), J6_from=round(j6[a]), J6_to=round(j6[b]), net=round(d), phase=fr[b]["phase"][:70]))
    top = max(segs, key=lambda ab: max(j6[ab[0]:ab[1] + 1]) - min(j6[ab[0]:ab[1] + 1])) if segs else (0, 0)
    a, b = top
    print(json.dumps(dict(order=r["items"], J6_min=round(min(j6)), J6_max=round(max(j6)), moves=len(segs),
                          biggest_move=dict(t=round(fr[a]["t"], 1), J6_from=round(j6[a]), J6_to=round(j6[b]),
                                            span=round(max(j6[a:b + 1]) - min(j6[a:b + 1])), phase=fr[b]["phase"][:60]),
                          over180=big), ensure_ascii=False))
