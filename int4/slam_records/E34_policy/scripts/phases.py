"""50 Hz 기록 csv (t phase cx cy cw x y z yaw vx vy wz roll pitch) → 구간별 평균 표. 구간마다 처음 1초는 뺀다. phases.py <csv>..."""
import csv, sys
from itertools import groupby
for f in sys.argv[1:]:
    R = list(csv.DictReader(open(f))); print(f)
    for ph, g in groupby(R, key=lambda r: r["phase"]):
        g = [{k: (v if k == "phase" else float(v)) for k, v in r.items()} for r in g]; h = [r for r in g if r["t"] >= g[0]["t"] + 1] or g; m = lambda k: sum(r[k] for r in h) / len(h); a = lambda k: max(abs(r[k]) for r in h)
        print(f"  {ph:14s} vx {m('vx'):+.2f}/{m('cx'):+.2f}  vy {m('vy'):+.2f}/{m('cy'):+.2f}  wz {m('wz'):+.2f}/{m('cw'):+.2f}  높이 {m('z'):.3f}  |roll| {a('roll'):.1f}  |pitch| {a('pitch'):.1f}")
