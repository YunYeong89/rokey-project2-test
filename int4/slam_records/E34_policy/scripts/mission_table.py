"""4단계 표: int4/tools/summary.py 계산 + 두 로봇 최소 거리 · 최대 기울기. mission_table.py <run폴더>..."""
import csv, json, math, re, subprocess, sys
from pathlib import Path
import numpy as np
T = Path(__file__).resolve().parents[3] / "tools"; out = []
for d in map(Path, sys.argv[1:]):
    p = (d / "people.txt").read_text().strip(); l = subprocess.run([sys.executable, str(T / "summary.py"), f"{p}={d}"], capture_output=True, text=True).stdout.splitlines()[-1]; c = [x.strip() for x in l.strip("|").split("|")]
    R = list(csv.DictReader(open(d / "trace.csv"))); A = {r: np.array([[float(q[k]) for k in ("wall", "t", "x", "y", "up", "cmd_vx", "cmd_vy", "cmd_wz", "vx")] for q in R if q["robot"] == r]) for r in ("robot1", "robot2")}
    w = [float(x) for x in re.findall(r"\[(\d+\.\d+)\] \[mission_fsm\].*(?:임무 시작|임무 종료)", (d / "nav.log").read_text(errors="ignore"))]; a, b = (X[(X[:, 0] >= w[0]) & (X[:, 0] <= w[-1])] for X in A.values()); n = min(len(a), len(b)); a, b = a[:n], b[:n]
    go = np.abs(a[:, 5]) > .3; left = re.search(r"탐색 끝: 카메라로 안 본 곳 ([\d.]+)", (d / "planner.log").read_text(errors="ignore")); dist = lambda X: float(np.hypot(np.diff(X[:, 2]), np.diff(X[:, 3])).sum())  # noqa: E731
    out.append(dict(run=d.name, 끝=c[1], 찾음=c[2], 잘못=c[3], 지원=c[4], 시간=c[5], 넘어짐=c[6], 끼임=c[7], RTF=c[-1], 최소거리=round(float(np.hypot(a[:, 2] - b[:, 2], a[:, 3] - b[:, 3]).min()), 2), 기울기최대=round(math.degrees(math.acos(min(1, np.percentile(np.minimum(a[:, 4], b[:, 4]), .1)))), 1), 이동1=round(dist(a), 1), 이동2=round(dist(b), 1), 실제명령비=round(float(a[go, 8].mean() / a[go, 5].mean()), 2), 못본곳m2=float(left[1]) if left else None)); print(out[-1])
json.dump(out, open(sys.argv[1].rstrip("/") + "/../mission_table.json", "w"), ensure_ascii=False, indent=1)
