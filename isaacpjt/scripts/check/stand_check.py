#!/usr/bin/env python3
"""정지 (cmd = 0) 측정: 브리지 수정 (a)~(e) 를 하나씩 더해 켜며 bare 장면에서 30 s 서 있게 하고 표로 남긴다.

  python3 isaacpjt/scripts/check/stand_check.py                       # 0, a ~ d, e1 ~ e9 차례로 → ~/ares_logs/bridge_fix/RESULT.md
  python3 isaacpjt/scripts/check/stand_check.py --steps c,d           # 일부만 (표는 있는 JSON 전부로 다시 만든다)
  python3 isaacpjt/scripts/check/stand_check.py --summarize           # 표만
장면: --clear-debris bare (잔해 · 바닥 잔해 메시 제거, 병원 원래 바닥), 불 끔, headless, 로봇 한 대.
지표 (처음 2 s 는 착지라 제외): 종아리 std = 다리별 관절각 std 의 평균 (obs_check/REPORT.md 와 같은 정의),
      몸 높이 평균, yaw 변화 = 끝 - 시작 (펼친 각) 과 최대 벗어남, 넘어짐 횟수.
합격: std ≤ 0.05, 높이 0.30~0.31 m (소수 둘째 자리 반올림), |yaw| 최대 벗어남 ≤ 5° ("거의 없음" 을 이 값으로 잡음), 넘어짐 0.
GPU 를 쓰므로 학습 · 평가 · 다른 Isaac 이 돌고 있으면 시작하지 않는다. ROS 는 쓰지 않는다 (--no-ros).
"""
import argparse
import json
import math
import os
import signal
import statistics as st
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(os.path.dirname(HERE), "run_multi_bridge.sh")
HOME = os.path.expanduser("~")
STEPS = [                                          # 앞 단계 옵션을 그대로 두고 하나씩 더한다
    ("0", "수정 전 (정지 게이트 켬)", ["--stand-gate"]),
    ("a", "(a) 정지 게이트 제거", []),
    ("b", "(a)+(b) 발 마찰 0.8/0.6", ["--match-train-friction"]),
    ("c", "(a)~(c) 물리 직후 관측 · 정책", ["--match-train-friction", "--control-loop", "post"]),
    ("d", "(a)~(d) DCMotor, PhysX 게인 0", ["--match-train-friction", "--control-loop", "post", "--actuator", "dcmotor"]),
]
E_ITEMS = [                                        # physx_match.ITEMS 와 같은 순서, 하나씩 누적
    ("ccd", "장면 CCD 끔"), ("ext_forces", "외력을 TGS 반복마다"), ("bounce", "bounce threshold 0.5"),
    ("cylinder", "원기둥 충돌체 볼록 메시"), ("damping", "링크 감쇠 0"), ("depenetration", "침투 해소 속도 1.0"),
    ("max_velocity", "링크 최대 속도 1000"), ("solver", "솔버 반복 4/0"), ("asset", "학습 로봇 USD"),
]
for _i, (_k, _name) in enumerate(E_ITEMS, 1):
    STEPS.append((f"e{_i}", f"+ (e{_i}) {_name}", STEPS[4][2] + ["--match-train", ",".join(k for k, _ in E_ITEMS[:_i])]))
STD_MAX, H_MIN, H_MAX, YAW_MAX_DEG, SKIP_S = 0.05, 0.30, 0.31, 5.0, 2.0


def metrics(d):
    cols = d["series_cols"]
    rows = [r for r in d["series"] if r[0] >= SKIP_S]
    calf = [i for i, c in enumerate(cols) if "calf" in c]
    leg = [st.pstdev([r[i] for r in rows]) for i in calf]
    out = {"t0": rows[0][0], "t1": rows[-1][0], "calf_std": st.mean(leg), "calf_std_max": max(leg),
           "calf_mean": st.mean([r[i] for r in rows for i in calf]),
           "height": st.mean([r[1] for r in rows]), "height_min": min(r[1] for r in rows)}
    if "yaw" in cols:
        k, acc = cols.index("yaw"), [0.0]
        for a, b in zip(rows, rows[1:]):
            acc.append(acc[-1] + math.atan2(math.sin(b[k] - a[k]), math.cos(b[k] - a[k])))
        out.update(yaw_end=math.degrees(acc[-1]), yaw_max=math.degrees(max(abs(v) for v in acc)),
                   falls=int(d.get("falls", 0)))
        out["checks"] = {"std": out["calf_std"] <= STD_MAX, "높이": H_MIN <= round(out["height"], 2) <= H_MAX,
                         "yaw": out["yaw_max"] <= YAW_MAX_DEG, "넘어짐": out["falls"] == 0}
    return out


def busy():
    return subprocess.run(["pgrep", "-af", f"^{HOME}/isaacsim/kit/python/bin/python3|^{HOME}/il/bin/python"],
                          capture_output=True, text=True).stdout.strip()


def run(key, opts, out, args):
    js = os.path.join(out, f"{key}.json")
    if os.path.exists(js):
        os.replace(js, js + ".old")
    cmd = [RUN, "--headless", "--no-fire", "--no-ros", "--robots", "1", "--spawns", args.spawn, "--clear-debris", "bare",
           "--lidar-robots", "none", "--no-realtime", "--spawn-poses-out", "", "--obs-dump", js, "--obs-dump-at", "5",
           "--obs-dump-until", str(args.seconds), "--trace", os.path.join(out, f"trace_{key}"),
           "--perf-csv", os.path.join(out, f"perf_{key}.csv"),
           "--physx-report", os.path.join(out, f"physx_{key}.json"), *opts]
    if args.policy:
        cmd += ["--policy", args.policy]
    print(f"[Stand] {key}: {' '.join(opts) or '(옵션 없음)'}", flush=True)
    with open(os.path.join(out, f"{key}.log"), "w", encoding="utf-8") as fh:
        p = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, start_new_session=True,
                             env=dict(os.environ, ARES_ROS_DOMAIN_ID="77"))
        try:
            p.wait(timeout=args.timeout)
        except subprocess.TimeoutExpired:
            print(f"[Stand] {key}: {args.timeout:.0f} s 안에 안 끝나 종료", flush=True)
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(p.pid, sig)
                    p.wait(timeout=20)
                    break
                except (subprocess.TimeoutExpired, ProcessLookupError):
                    continue
    ok = os.path.exists(js)
    print(f"[Stand] {key}: {'측정 완료' if ok else '결과 JSON 없음, 로그 확인'}", flush=True)
    return ok


def summarize(out):
    L = ["# 브리지 수정 (a)~(e) 정지 측정", "", f"갱신 {time.strftime('%Y-%m-%d %H:%M')}. " + __doc__.split("장면: ")[1].split("GPU 를")[0].strip(), "",
         "| 단계 | 종아리 std (다리 평균 / 최대) | 종아리 평균 | 몸 높이 평균 / 최저 [m] | yaw 끝 / 최대 벗어남 [°] | 넘어짐 | 총 질량 [kg] | 판정 |",
         "|---|---|---|---|---|---|---|---|"]
    for key, name, _opts in STEPS:
        p = os.path.join(out, f"{key}.json")
        if not os.path.exists(p):
            L.append(f"| {name} | - | - | - | - | - | - | 결과 없음 |")
            continue
        with open(p, encoding="utf-8") as fh:
            m = metrics(json.load(fh))
        bad = [k for k, v in m["checks"].items() if not v]
        mass = "-"
        rp = os.path.join(out, f"physx_{key}.json")
        if os.path.exists(rp):
            with open(rp, encoding="utf-8") as fh:
                rep = json.load(fh)
            mass = rep["runtime"].get("total_mass", "-")
            if rep["not_applied"]:
                bad.append(f"설정 적용 안 됨 {rep['not_applied']}")
        L.append(f"| {name} | {m['calf_std']:.3f} / {m['calf_std_max']:.3f} | {m['calf_mean']:.2f} | "
                 f"{m['height']:.3f} / {m['height_min']:.3f} | {m['yaw_end']:+.1f} / {m['yaw_max']:.1f} | {m['falls']} | {mass} | "
                 f"{'합격' if not bad else '불합격 (' + ', '.join(bad) + ')'} |")
    L += ["", "기준 (Isaac Lab, 2026-12-11 측정, 10 s): 종아리 std 0.027, 몸 높이 0.310 m.", ""]
    path = os.path.join(out, "RESULT.md")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L))
    print("\n".join(L) + f"\n→ {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--steps", default=",".join(s[0] for s in STEPS))
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--spawn", default="-4.8,4.0,0.0")
    ap.add_argument("--policy", default="", help="다른 정책으로 측정 (기본: 브리지 기본 rough_2026)")
    ap.add_argument("--out", default="~/ares_logs/bridge_fix")
    ap.add_argument("--timeout", type=float, default=420.0)
    ap.add_argument("--summarize", action="store_true")
    args = ap.parse_args([a for a in sys.argv[1:]])
    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)
    if not args.summarize:
        want = args.steps.split(",")
        for key, _name, opts in STEPS:
            if key not in want:
                continue
            if busy():
                print(f"[Stand] 다른 Isaac · 학습이 돌고 있어 멈춤:\n{busy()[:300]}", flush=True)
                return 3
            run(key, opts, out, args)
            time.sleep(5)
    summarize(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
