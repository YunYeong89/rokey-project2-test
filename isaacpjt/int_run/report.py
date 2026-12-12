#!/usr/bin/env python3
"""결과 집계: monitor.jsonl + 브리지 로그 + gait CSV + 임무 JSON → 화면 표.
얼어붙음 = 정책에 들어간 명령이 |vx|≥0.25 또는 |wz|≥0.2 인데 1 s 평균 이동속도 <0.05 m/s, 평균 회전 <0.1 rad/s 인 상태가 2 s 이상."""
import argparse, csv, glob, json, math, os, re
L = os.path.expanduser("~/ares_logs")
ap = argparse.ArgumentParser(); ap.add_argument("--monitor", default=f"{L}/int1_monitor.jsonl")
ap.add_argument("--bridge", default=f"{L}/int1_bridge.log"); ap.add_argument("--gait", default=f"{L}/int1_gait"); a = ap.parse_args()
M = [json.loads(x) for x in open(a.monitor, encoding="utf-8")]
S = [m for m in M if m["kind"] == "state"]
run = [m for m in S if m["state"] not in ("IDLE", "DONE", "ERROR")]
if not run: raise SystemExit("임무가 시작되지 않음")
t0, s0 = run[0]["t"], run[0]["sim"] or 0.0
endm = next((m for m in S if m["t"] > t0 and m["state"] in ("IDLE", "DONE", "ERROR")), M[-1]); s1 = endm["sim"]
print(f"## 임무 {endm['t']-t0:.1f} s (실제), 시뮬레이션 {s0:.1f}~{s1:.1f} s, RTF {(s1-s0)/(endm['t']-t0):.2f}, 끝 상태 {endm.get('state')}")
print("\n## 상태 변화"); [print(f"  +{m['t']-t0:6.1f} s  {m['state']}") for m in S if m["t"] >= t0]
print("\n## 이벤트"); [print(f"  +{m['t']-t0:6.1f} s  [{m['robot'] or '임무'}] {m['level']}: {m['text']}") for m in M if m["kind"] == "event" and m["t"] >= t0 - 1]
o = [m for m in M if m["kind"] == "odom" and t0 < m["t"] < endm["t"]]
if o: print("\nodom Hz 평균/최저:", {r: (round(sum(m['hz'][r] for m in o)/len(o), 1), min(m['hz'][r] for m in o)) for r in ("robot1", "robot2")})
print("\n## 브리지 로그 (넘어짐)"); log = open(a.bridge, errors="replace").read() if os.path.exists(a.bridge) else ""
f = re.findall(r"\[Multi\] \w+ 넘어짐[^\n]*", log); print("  " + ("\n  ".join(f) if f else "없음"))
r = [float(x) for x in re.findall(r"rtf=([\d.]+)", log)]
if r: print(f"브리지 10 s RTF: 평균 {sum(r)/len(r):.2f}, 최저 {min(r):.2f} (전체 실행)")
def lurches(path, t_from, deg=40.0, gap=1.0):
    """기울기가 deg 를 넘은 순간들. gap 초 안에 다시 넘으면 한 번으로 센다. 넘어짐 (75.5 도 초과) 으로 이어진 것은 뺀다."""
    out = []
    for x in csv.DictReader(open(path)):
        if not x["t"] or float(x["t"]) < t_from or float(x["tilt_deg"] or 0) <= deg: continue
        t, v = float(x["t"]), float(x["tilt_deg"])
        if not out or t - out[-1]["end"] > gap: out.append({"max": 0.0})
        e = out[-1]; e["end"] = t
        if v > e["max"]: e.update(max=v, t=t, x=float(x["x"]), y=float(x["y"]), vx=float(x["cmd_vx"] or 0), wz=float(x["cmd_wz"] or 0))
    return [e for e in out if e["max"] <= 75.5]
paths = sorted(glob.glob(os.path.join(a.gait, "*_50hz.csv"))); LU = {os.path.basename(p)[:-9]: lurches(p, s0) for p in paths}
print(f"\n## 넘어짐 {len(f)} 번 · 40° 넘는 쏠림 {sum(map(len, LU.values()))} 번 (따로 셈, 임무 시작부터 기록 끝까지)")
for ns, es in LU.items():
    for e in es: print(f"  {ns} sim +{e['t']-s0:.1f} s{' (임무 끝난 뒤)' if e['t'] > s1 else ''}: 최대 {e['max']:.0f}°, ({e['x']:.2f}, {e['y']:.2f}), 명령 vx {e['vx']:.2f} wz {e['wz']:.2f}")
for p in paths:
    rows = [x for x in csv.DictReader(open(p)) if x["t"] and x["act_FL_hip"] != ""]
    F = lambda x, k: float(x[k] or 0); rows = [x for x in rows if s0 <= F(x, "t") <= s1]; ns = os.path.basename(p)[:-9]
    if not rows: print(ns, "기록 없음"); continue
    d = sum(min(.2, math.dist((F(p_, "x"), F(p_, "y")), (F(q, "x"), F(q, "y")))) for p_, q in zip(rows[::10], rows[10::10]))
    ask = lambda x: abs(F(x, "cmd_vx")) >= .25 or abs(F(x, "cmd_wz")) >= .2
    W = 50; T = []; st = None
    for i in range(W, len(rows)):
        w = rows[i-W:i+1]; e = all(map(ask, w[::10])) and math.dist((F(w[0], "x"), F(w[0], "y")), (F(w[-1], "x"), F(w[-1], "y"))) < .05 \
            and abs(sum(F(v, "wz_b") for v in w)/len(w)) < .1
        if e and st is None: st = i-W
        if st is not None and (not e or i == len(rows)-1):
            dur = F(rows[i], "t")-F(rows[st], "t")
            if dur >= 2: T.append((F(rows[st], "t")-s0, dur, rows[st]))
            st = None
    cut = sum(abs(F(x, "raw_vx")) > .01 and abs(F(x, "cmd_vx")) < .01 for x in rows)*.02
    mv = [math.hypot(F(x, "vx_b"), F(x, "vy_b")) for x in rows if F(x, "cmd_vx") >= .45]
    print(f"\n## {ns}: 이동 {d:.1f} m, 전진 명령 0.5 일 때 평균 속도 {sum(mv)/max(1,len(mv)):.2f} m/s, 높이 평균 {sum(F(x,'z') for x in rows)/len(rows):.3f}, "
          f"전진 명령이 0 으로 잘린 시간 {cut:.1f} s, 토크 한계 {100*sum(F(x,'tau_sat') for x in rows)/len(rows):.1f} %")
    print("  얼어붙음:", "없음" if not T else "")
    for t, dur, x in T: print(f"   sim +{t:.1f} s, {dur:.1f} s 동안, ({F(x,'x'):.2f}, {F(x,'y'):.2f}) yaw {F(x,'yaw_deg'):.0f}° 명령 vx {F(x,'cmd_vx'):.2f} wz {F(x,'cmd_wz'):.2f}")
js = [p for p in glob.glob(f"{L}/mission_*.json") if os.path.getmtime(p) >= t0 - 1]
for p in sorted(js)[:1]: print("\n## 결과 JSON", p); print(open(p).read())
