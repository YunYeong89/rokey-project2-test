import sys, math, json, os, numpy as np
D = np.load(sys.argv[1]); N = int(D["N"]); dt = float(D["dt"]); C = D["combos"]; a, b, s = (int(x / dt) for x in (4, 22, 25))
t0 = int(2 / dt); rows = []
for i, (vx, wz) in enumerate(C):
    e = slice(i * N, (i + 1) * N); sg = np.sign(D["cmd"][e, 2]); sg[sg == 0] = 1
    tilt, term = D["tilt"][:, e], D["term"][:, e]
    fall = (tilt > 75.5) | (term > 0); fr = fall[t0:b].any(0); fs = fall[b:s].any(0) & ~fr; big = (tilt[t0:b] > 40).any(0); bigs = (tilt[b:s] > 40).any(0) & ~fr
    ok = ~fr; w = D["wz"][a:b, e] * sg; sp = np.hypot(D["vx"][a:b, e], D["vy"][a:b, e])
    # 얼어붙음: 1 s 평균 회전이 명령의 20 % 미만이고 속도 0.05 m/s 미만인 1 s 창이 하나라도 있음
    k = int(1 / dt); n = (b - a) // k; wm = w[:n * k].reshape(n, k, N).mean(1); cm = lambda x: x[a:a + n * k, e].reshape(n, k, N).mean(1)
    vm = np.hypot(cm(D["vx"]), cm(D["vy"])); fz = ((np.abs(wm) < .2 * wz) & (vm < .05)).any(0) if wz > 0 else (vm < .05).any(0)
    # 반경: 실제 위치 자취의 중심에서 거리 (한 바퀴 구간씩), 제자리 · 직진도 같은 식
    W = w.mean(0); rad = np.full(N, np.nan)
    if wz > 0:
        for j in np.where(ok)[0]:
            m = int(min(b - a, 2 * math.pi / max(abs(W[j]), 1e-3) / dt)); x, y = D["x"][a:a + m, e][:, j], D["y"][a:a + m, e][:, j]
            cx, cy = x.mean(), y.mean(); rad[j] = np.hypot(x - cx, y - cy).mean()
    rows.append(dict(vx=float(vx), wz=float(wz), falls=int(fr.sum()), falls_L=int(fr[sg > 0].sum()), falls_R=int(fr[sg < 0].sum()), stop_falls=int(fs.sum()),
        big=int(big.sum()), stop_big=int(bigs.sum()), wz_real=float(W[ok].mean()) if ok.any() else None, pct=float(100 * W[ok].mean() / wz) if wz and ok.any() else None,
        speed=float(sp[:, ok].mean()) if ok.any() else None, R_cmd=float(vx / wz) if wz else None, R=float(np.nanmean(rad)) if wz and ok.any() else None,
        R95=float(np.nanpercentile(rad, 95)) if wz and ok.any() else None, freeze=int((fz & ok).sum()), tilt99=float(np.percentile(tilt[a:b], 99))))
json.dump(rows, open(sys.argv[2], "w"), indent=1)
print("vx   wz   | 넘어짐(L/R) 정지때 | >40° 회전/정지 | 실제wz  %  | 속도 | 반경 명령/실제/95% | 얼음 | 기울기99%")
f = lambda v, p=2: "-" if v is None else f"{v:.{p}f}"
for r in rows: print(f"{r['vx']:.2f} {r['wz']:.2f} | {r['falls']}({r['falls_L']}/{r['falls_R']}) {r['stop_falls']} | {r['big']}/{r['stop_big']} | {f(r['wz_real'])} {f(r['pct'],0)} | {f(r['speed'])} | {f(r['R_cmd'])}/{f(r['R'])}/{f(r['R95'])} | {r['freeze']} | {r['tilt99']:.1f}")
