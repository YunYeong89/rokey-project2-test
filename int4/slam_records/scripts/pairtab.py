import csv,numpy as np
R=[dict(q,run=f) for f in "AB" for q in csv.DictReader(open(f"/home/rokey/ares_logs/int4slam/pair_{f}.csv"))]
for mn in("base","ft"):
    for sz in("416","640"):
        Q=[q for q in R if q["model"]==mn and q["sz"]==sz]; s=f"{mn:5}{sz}: "
        for p in("stand","side","prone"):
            for lo,hi in((0,2),(2,4),(4,9)):
                v=[float(q["conf"])>=.35 for q in Q if q["kind"]=="person" and q["pose"]==p and lo<=float(q["dist"])<hi]; s+=f"{p} {lo}-{hi}m {sum(v)}/{len(v)}  "
        f=[int(q["n_false"]) for q in Q if q["kind"]=="frame"]; print(s,f"| 사람 아닌 박스 {sum(f)} / {len(f)} 프레임")
