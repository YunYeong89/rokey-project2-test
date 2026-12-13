# stats.py <run...> : SLAM 오차, 움직인 범위 · 거리, 가장 심한 빈 조각, 끼임 위치, 깊이 장애물
import sys; sys.path.insert(0,"/home/rokey/ares-int4/int4/slam_records/scripts")
from rec_lib import *; import re
for r in sys.argv[1:]:
    d=L+r; R=[q for q in csv.DictReader(open(d+"/trace.csv")) if q["robot"]=="robot1"]; x=np.array([float(q["x"]) for q in R]); y=np.array([float(q["y"]) for q in R]); W=list(csv.DictReader(open(d+"/watch.csv")))
    try: s=stat(d)
    except Exception as e: s=None
    m=re.findall(r"lidar_walls=(\d+) \| depth_obs=(\d+)",open(d+"/mapper.log").read()); b=open(d+"/bridge.log").read(); n=open(d+"/nav.log",errors="ignore").read()
    print(f"{r}: 오차 {s and (s['pos_mean_m'],s['pos_max_m'],s['yaw_mean_deg'])} | x {x.min():.1f}~{x.max():.1f} y {y.min():.1f}~{y.max():.1f} 거리 {np.hypot(np.diff(x),np.diff(y)).sum():.0f} m | 빈조각 최대 {max(float(W[-1][f'e{i}']) for i in range(5))} | 벽·깊이 {m and m[-1]} | 몸빼기 {b.count('몸 빼기')} | 후보 "+" ".join(re.findall(r"후보 \d+ \(.*?\) 신뢰도 [\d.]+",b))+f" | 정지대기 {n.count('정지 대기')}")
