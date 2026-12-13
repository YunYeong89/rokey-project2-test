#!/usr/bin/env python3
"""씨앗 여러 개의 임무를 모아 평균 ± 표준편차 (작업 15).  seed_table.py <run 폴더 이름 앞부분> 1 2 3 … [--json 파일]      예: seed_table.py ~/ares_logs/int4slam/S15_seed 1 2 3"""
import csv, json, re, statistics as st, subprocess, sys
from pathlib import Path
import numpy as np
H = Path(__file__).resolve().parent; sys.path[:0] = [str(H), str(H.parent)]
from scenario import scenario  # noqa: E402

a = sys.argv[1:]; js = a.pop(a.index("--json") + 1) if "--json" in a else None; a = [x for x in a if x != "--json"]; pre, S = a[0], a[1:]; arg = [f"{scenario(s)[0]}={Path(pre + s).expanduser()}" for s in S]; tmp = str(Path(pre).expanduser().parent / "seed_metrics.json")
subprocess.run([sys.executable, str(H / "metrics.py"), *arg, "--json", tmp], check=True, stdout=subprocess.DEVNULL); M = json.loads(Path(tmp).read_text()); T = subprocess.run([sys.executable, str(H / "summary.py"), *arg], capture_output=True, text=True).stdout.splitlines()[2:]; out = []
for s, m, l in zip(S, M, T):
    d = Path(pre + s).expanduser(); c = [x.strip() for x in l.strip("|").split("|")]; nav = (d / "nav.log").read_text(errors="ignore"); W = np.array([[float(q["wall"]), float(q["t"])] for q in csv.DictReader(open(d / "trace.csv")) if q["robot"] == "robot1"]); sim = lambda w: float(np.interp(float(w), W[:, 0], W[:, 1]))  # noqa: E731
    seen = {int(k): sim(w) for w, k in re.findall(r"\[(\d+\.\d+)\] \[mission_fsm\].*후보 (\d+) 발견", nav)}; got = {}
    for w, k in re.findall(r"\[(\d+\.\d+)\] \[robot_task_server\]: \[robot2\] SUPPORT 요구조자 (\d+) 물자 지원: 도착", nav): got.setdefault(int(k), sim(w))
    R = [float(x) for x in re.findall(r"\[SIM\] t=\d+ RTF=([\d.]+)", (d / "sim.log").read_text(errors="ignore"))][2:]; E = np.genfromtxt(d / "pose.csv", delimiter=",", names=True); e = np.hypot(E["gx"] - E["sx"], E["gy"] - E["sy"]); e = e[np.isfinite(e)]; pose = {}
    for p in m["persons"]: q = pose.setdefault(p["pose"], [0, 0]); q[0] += p["confirmed"] is not None; q[1] += 1
    conf = [max(0.0, p["confirmed"]) for p in m["persons"] if p["confirmed"] is not None]; err = [q["err_body"] for q in m["cand"] if q["err_body"] < 1.2]
    out.append(dict(seed=int(s), end=c[1], found=int(c[2].split("/")[0]), people=int(c[2].split("/")[1]), poses=pose, false=int(c[3]), support=c[4], mission_s=m["mission_s"], first_s=min(conf, default=None), all_found_s=max(conf) if len(conf) == len(m["persons"]) else None, person_s=[p["confirmed"] for p in m["persons"]], map_cov=m["map_cov"], cam_cov=m["cam_cov"], map_t90=m["map_t90"], cam_t90=m["cam_t90"], response_s=[round(got[k] - seen[k], 1) for k in got if k in seen], yields=int(c[8]), robots_min=m["robots_min_dist"], falls=int(c[6]), stuck=int(c[7]), rtf_mean=float(np.mean(R)), rtf_min=min(R), slam_mean=float(e.mean()), slam_max=float(e.max()), entries=m["entries"], passed=m["passed"], new=m["new"], passed_new=m["passed_new"], pos_err=err))
F = lambda v, n=0: "-" if v is None else f"{v:.{n}f}"  # noqa: E731
print("| 씨앗 | 끝 | 찾음 | 오탐 | 지원 | 임무 [s] | 첫 발견 | 마지막 발견 | 지도/카메라 | 지도/카메라 90% [s] | 지원 응답 평균 [s] | 양보 | 최소 거리 [m] | 넘어짐/끼임 | RTF 평균/최저 | SLAM 오차 평균/최대 [m] |\n|" + "---|" * 16)
for r in out: print(f"| {r['seed']} | {r['end']} | {r['found']}/{r['people']} | {r['false']} | {r['support']} | {F(r['mission_s'])} | {F(r['first_s'])} | {F(r['all_found_s'])} | {r['map_cov']:.0%} / {r['cam_cov']:.0%} | {F(r['map_t90'])} / {F(r['cam_t90'])} | {F(st.mean(r['response_s']) if r['response_s'] else None)} | {r['yields']} | {r['robots_min']} | {r['falls']} / {r['stuck']} | {r['rtf_mean']:.2f} / {r['rtf_min']:.2f} | {r['slam_mean']:.3f} / {r['slam_max']:.2f} |")
ag = {}
for k, n in (("mission_s", "임무 시간 (모두)"), ("first_s", "첫 발견"), ("all_found_s", "마지막 발견"), ("map_cov", "지도 비율"), ("cam_cov", "카메라 비율"), ("map_t90", "지도 90%"), ("cam_t90", "카메라 90%"), ("false", "오탐"), ("yields", "양보"), ("robots_min", "로봇 최소 거리"), ("stuck", "끼임"), ("falls", "넘어짐"), ("rtf_mean", "RTF 평균"), ("rtf_min", "RTF 최저"), ("slam_mean", "SLAM 오차 평균"), ("slam_max", "SLAM 오차 최대")):
    v = [r[k] for r in out if r[k] is not None]; ag[k] = (st.mean(v), st.pstdev(v) if len(v) < 2 else st.stdev(v), min(v), max(v), len(v)) if v else None; v and print(f"{n}: {ag[k][0]:.3g} ± {ag[k][1]:.2g} (최소 {min(v):.3g}, 최대 {max(v):.3g}, {len(v)}번)")
P = {}
for r in out:
    for p, (x, y) in r["poses"].items(): q = P.setdefault(p, [0, 0]); q[0] += x; q[1] += y
z = [x for r in out for x in r["response_s"]]; e = [x for r in out for x in r["pos_err"]]; ok = [r["mission_s"] for r in out if r["end"] == "COMPLETED"]
print("자세별 찾음", P, "| 합", sum(r["found"] for r in out), "/", sum(r["people"] for r in out), "| 완료", len(ok), "/", len(out)); z and print(f"지원 응답 {st.mean(z):.0f} ± {st.pstdev(z):.0f} s ({len(z)}번)"); e and print(f"좌표 오차 {st.mean(e):.2f}, 최대 {max(e):.2f} ({len(e)})"); ok and print(f"완료한 임무 시간 {st.mean(ok):.0f} ± {st.pstdev(ok):.0f}")
print("지나침", sum(r["passed"] for r in out), "/", sum(r["entries"] for r in out), "못 찾은 사람", sum(r["passed_new"] for r in out), "/", sum(r["new"] for r in out))
if js: Path(js).write_text(json.dumps(dict(runs=out, summary=ag, poses=P), ensure_ascii=False, indent=1))
