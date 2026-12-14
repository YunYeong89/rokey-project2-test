#!/usr/bin/env python3
"""E35 ③ 구성별 합계 표. percep_table.py <percep_metrics.py --json 결과> [seed 목록 1,2,3]
임무 끝남 = 시간 제한(600초)에 걸리지 않고 끝난 것. 시간 평균은 제한에 걸린 주행을 600초로 넣으므로 실제보다 짧게 나온다."""
import json, sys
import numpy as np
D = json.load(open(sys.argv[1])); D = D if isinstance(D, list) else list(D.values()); W = set(sys.argv[2].split(",")) if len(sys.argv) > 2 else None
D = [r for r in D if not W or r["run"].rsplit("_s", 1)[1] in W]; LIM = 595
print("| 구성 | 주행 | 옆 사람 지나침 | 모든 접근에서 지나침 | 멈춤 (번 · 초) | 제자리 대기 명령 (번 · 초) | 제자리 회전 | 찾은 사람 | 잘못 찾음 | 첫 · 마지막 발견 (초) | 좌표 오차 (m) | 제한 안에 끝남 | 임무 시간 평균 (최소~최대) | 카메라 탐색 · 90% (초) | 이동 (m) | RTF 평균 · 최저 | 넘어짐 · 끼임 | 두 로봇 최소 거리 (m) |\n|" + "---|" * 18)
for k in ("A", "B1", "C2", "D", "E", "F"):
    R = [r for r in D if r["kind"].strip() == k]
    if not R: continue
    s = lambda n: sum(r[n] or 0 for r in R); m = lambda n: float(np.mean([r[n] for r in R if r[n] is not None])); T = [r["mission_s"] for r in R]  # noqa: E731
    print(f"| {k} | {len(R)} | {s('side_passed')}/{s('side')} | {s('passed')}/{s('entries')} | {s('stops')} · {s('stop_s'):.1f} | {s('holds')} · {s('hold_s'):.0f} | {s('spins')} | {s('found')}/{s('people')} | {s('wrong')} | {m('first_s'):.0f} · {m('last_s'):.0f} | {m('err_m'):.2f} | {sum(t < LIM for t in T)}/{len(R)} | {m('mission_s'):.0f} ({min(T)}~{max(T)}) | {m('cam') * 100:.1f}% · {m('cam_t90'):.0f} | {m('dist_m'):.0f} | {m('rtf'):.3f} · {min(r['rtf_min'] for r in R):.2f} | {s('falls') + s('falls2')} · {s('stuck')} | {min((r['min_d'] for r in R if r['min_d'] is not None), default=float('nan')):.2f} |")
