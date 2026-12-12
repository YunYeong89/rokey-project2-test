#!/usr/bin/env python3
"""정지 (cmd = 0) 측정: 브리지 수정 (a)~(e) 를 하나씩 더해 켜며 bare 장면에서 30 s 서 있게 하고 표로 남긴다.

  python3 isaacpjt/scripts/check/stand_check.py                       # 0, a ~ d, e1 ~ e9 차례로 → ~/ares_logs/bridge_fix/RESULT.md
  python3 isaacpjt/scripts/check/stand_check.py --steps c,d           # 일부만 (표는 있는 JSON 전부로 다시 만든다)
  python3 isaacpjt/scripts/check/stand_check.py --summarize           # 표만
  python3 isaacpjt/scripts/check/stand_check.py --combo R1,R2,R3,R4,R5,R5b          # 지정 조합 → RESULT_COMBO.md
  python3 isaacpjt/scripts/check/stand_check.py --combo R1 --policies hf=,ares=~/x/policy.pt   # 정책 비교
장면: --clear-debris bare (잔해 · 바닥 잔해 메시 제거, 병원 원래 바닥), 불 끔, headless, 로봇 한 대.
지표 (처음 2 s 는 착지라 제외): 종아리 std = 다리별 관절각 std 의 평균 (obs_check/REPORT.md 와 같은 정의),
      몸 높이 평균, yaw 변화 = 끝 - 시작 (펼친 각) 과 최대 벗어남, 넘어짐 횟수.
합격: std ≤ 0.05, 높이 0.30~0.31 m (소수 둘째 자리 반올림), |yaw| 최대 벗어남 ≤ 5° ("거의 없음" 을 이 값으로 잡음), 넘어짐 0.
GPU 를 쓰므로 학습 · 평가 · 다른 Isaac 이 돌고 있으면 시작하지 않는다. ROS 는 쓰지 않는다 (--no-ros).
"""
import argparse
import hashlib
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
# --- 지정 조합 (--combo). 항목 이름: b, c, d, e1 ~ e9, e7r (최대 각속도를 rad/s 로 해석), plane (평평한 바닥), gate (정지 게이트 켬)
E_KEY = {f"e{i}": k for i, (k, _n) in enumerate(E_ITEMS, 1)}
E_KEY["e7r"] = "max_velocity_rad"
_R1 = ["b", "c", "d", "e2", "e5", "e6", "e8", "e9"]
COMBOS = {
    "R1": (_R1, "a + b, c, d, e2, e5, e6, e8, e9"),
    "R2": ([k for k in _R1 if k != "d"], "R1 - d (DCMotor 끔)"),
    "R3": ([k for k in _R1 if k != "c"], "R1 - c (물리 직전 관측)"),
    "R4": (_R1 + ["plane"], "R1 + 평평한 ground plane"),    # 병원 바닥도 원래 같은 무한 평면이라 R1 과 같게 나오는 것이 정상
    "R5": (_R1 + ["e7r"], "R1 + e7 을 1000 rad/s 로 해석"),
    "R5b": (_R1 + ["e7"], "R1 + e7 학습 값 그대로 (1000 deg/s)"),
}


def combo_opts(items):
    """['b', 'e2', ...] → 브리지 옵션. 모르는 이름 · 겹치는 항목은 ValueError."""
    flags = {"b": ["--match-train-friction"], "c": ["--control-loop", "post"], "d": ["--actuator", "dcmotor"],
             "plane": ["--ground-plane"], "gate": ["--stand-gate"], "a": []}
    bad = [k for k in items if k not in flags and k not in E_KEY]
    if bad:
        raise ValueError(f"모르는 항목 {bad} (가능: {', '.join([*flags, *E_KEY])})")
    if "e7" in items and "e7r" in items:
        raise ValueError("e7 과 e7r 은 함께 쓸 수 없습니다")
    out = [x for k in flags if k in items for x in flags[k]]
    e = [v for k, v in E_KEY.items() if k in items]
    return out + (["--match-train", ",".join(e)] if e else [])


def parse_combos(text):
    """'R1,R4,내이름=b+c+e2' → [(이름, 항목, 설명)]"""
    out = []
    for part in (t.strip() for t in text.split(",") if t.strip()):
        name, eq, spec = part.partition("=")
        if eq:
            items = [k.strip() for k in spec.split("+") if k.strip()]
            desc = "a + " + ", ".join(k for k in items if k != "a")
        elif name in COMBOS:
            items, desc = COMBOS[name]
        else:
            raise ValueError(f"모르는 조합 {name!r} (가능: {', '.join(COMBOS)} 또는 이름=b+c+e2)")
        if not name.replace("-", "").replace("_", "").isalnum():
            raise ValueError(f"조합 이름은 글자 · 숫자 · - · _ 만: {name!r}")
        combo_opts(items)
        out.append((name, items, desc))
    return out


def parse_policies(text):
    """'hf=,ares=~/x/policy.pt' → [(이름, 경로)] (빈 경로 = 브리지 기본 HF rough_2026)"""
    out = []
    for part in (t.strip() for t in text.split(",") if t.strip()):
        name, eq, path = part.partition("=")
        path = os.path.abspath(os.path.expanduser(path)) if path else ""
        if not eq or not name.isalnum():
            raise ValueError(f"--policies 형식은 이름=경로: {part!r}")
        if path and not os.path.isfile(path):
            raise ValueError(f"정책 파일이 없습니다: {path}")
        out.append((name, path))
    return out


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
    """다른 Isaac · 학습 프로세스 (GPU 를 쓰는 것). 그래프만 보는 tensorboard 는 뺀다."""
    out = subprocess.run(["pgrep", "-af", f"^{HOME}/isaacsim/kit/python/bin/python3|^{HOME}/il/bin/python"],
                         capture_output=True, text=True).stdout
    return "\n".join(line for line in out.splitlines() if "/tensorboard" not in line).strip()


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


def sha(path):
    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def run_combos(args, out):
    """조합 x 정책 을 차례로 재고 RESULT_COMBO.md 를 만든다. → 종료 코드"""
    rec_path = os.path.join(out, "combo_runs.json")
    recs = {}
    if os.path.exists(rec_path):
        with open(rec_path, encoding="utf-8") as fh:
            recs = json.load(fh)
    failed = 0
    if not args.summarize:
        default = os.path.join(os.path.dirname(os.path.dirname(HERE)), "policies", "go2", "rough_2026", "policy.pt")
        for name, items, desc in parse_combos(args.combo):
            for pol, path in parse_policies(args.policies):
                if busy():
                    print(f"[Stand] 다른 Isaac · 학습이 돌고 있어 멈춤:\n{busy()[:300]}", flush=True)
                    return 3
                key = f"{name}_{pol}"
                args.policy = path
                ok = run(key, combo_opts(items), out, args)
                failed += not ok
                recs[key] = {"combo": name, "items": items, "desc": desc, "policy": pol, "path": path or default,
                             "sha256": sha(path or default), "time": time.strftime("%m-%d %H:%M"), "ok": ok,
                             "opts": combo_opts(items), "spawn": args.spawn}
                with open(rec_path, "w", encoding="utf-8") as fh:
                    json.dump(recs, fh, indent=1, ensure_ascii=False)
                summarize_combos(recs, out)
                time.sleep(5)
    summarize_combos(recs, out, show=True)
    return 4 if failed else 0


def summarize_combos(recs, out, show=False):
    L = ["# 지정 조합 정지 측정", "", f"갱신 {time.strftime('%Y-%m-%d %H:%M')}. " + __doc__.split("장면: ")[1].split("GPU 를")[0].strip(), "",
         "| 조합 | 정책 | 켠 항목 | 종아리 std (평균 / 최대) | 몸 높이 평균 / 최저 [m] | yaw 끝 / 최대 [°] | 넘어짐 | 총 질량 [kg] | 판정 |",
         "|---|---|---|---|---|---|---|---|---|"]
    for key, r in sorted(recs.items()):
        js, rp = os.path.join(out, f"{key}.json"), os.path.join(out, f"physx_{key}.json")
        if not r["ok"] or not os.path.exists(js):
            L.append(f"| {r['combo']} | {r['policy']} | {r['desc']} | - | - | - | - | - | 측정 실패 (`{key}.log`) |")
            continue
        with open(js, encoding="utf-8") as fh:
            m = metrics(json.load(fh))
        bad, mass = [k for k, v in m["checks"].items() if not v], "-"
        if os.path.exists(rp):
            with open(rp, encoding="utf-8") as fh:
                rep = json.load(fh)
            mass = rep["runtime"].get("total_mass", "-")
            if rep["not_applied"]:
                bad.append(f"설정 적용 안 됨 {rep['not_applied']}")
        L.append(f"| {r['combo']} | {r['policy']} | {r['desc']} | {m['calf_std']:.3f} / {m['calf_std_max']:.3f} | "
                 f"{m['height']:.3f} / {m['height_min']:.3f} | {m['yaw_end']:+.1f} / {m['yaw_max']:.1f} | {m['falls']} | {mass} | "
                 f"{'합격' if not bad else '불합격 (' + ', '.join(bad) + ')'} |")
    L += ["", "적용 확인 (실행 중 PhysX 에서 읽음):", "",
          "| 조합 | 정책 | 로봇 아래 바닥 | 측정 중 최대 링크 각속도 [rad/s] | 최대 각속도 시험 (200 rad/s 로 돌린 한 스텝 뒤) |", "|---|---|---|---|---|"]
    for key, r in sorted(recs.items()):
        js, rp = os.path.join(out, f"{key}.json"), os.path.join(out, f"physx_{key}.json")
        if not (r["ok"] and os.path.exists(js) and os.path.exists(rp)):
            continue
        with open(js, encoding="utf-8") as fh:
            pk = (json.load(fh).get("peak_link_speed") or {}).get("angular_radps", {})
        with open(rp, encoding="utf-8") as fh:
            rep = json.load(fh)
        L.append(f"| {r['combo']} | {r['policy']} | {', '.join(rep.get('floor_prims', ['-']))} | "
                 f"{pk.get('max', '-')} ({pk.get('link', '-')}) | {rep.get('max_velocity_probe', {}).get('after_step_radps', '-')} |")
    L += ["", "정책 파일:"] + [f"- {p}: `{path}` (sha256 `{h}`)" for p, path, h in
                              sorted({(r["policy"], r["path"], r["sha256"]) for r in recs.values()})]
    L += ["", "기준 (Isaac Lab, HF 정책, 10 s): 종아리 std 0.027, 몸 높이 0.310 m.", ""]
    path = os.path.join(out, "RESULT_COMBO.md")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L))
    if show:
        print("\n".join(L) + f"\n→ {path}", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--steps", default=",".join(s[0] for s in STEPS))
    ap.add_argument("--combo", default="", help="지정 조합: R1 ~ R5, R5b 또는 이름=b+c+e2 (쉼표로 여러 개) → RESULT_COMBO.md")
    ap.add_argument("--policies", default="hf=", help="--combo 를 잴 정책들: 이름=경로 쉼표 목록 (빈 경로 = 기본 HF)")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--spawn", default="-4.8,4.0,0.0")
    ap.add_argument("--policy", default="", help="다른 정책으로 측정 (기본: 브리지 기본 rough_2026)")
    ap.add_argument("--out", default="~/ares_logs/bridge_fix")
    ap.add_argument("--timeout", type=float, default=420.0)
    ap.add_argument("--summarize", action="store_true")
    args = ap.parse_args()
    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)
    if args.combo:
        try:
            return run_combos(args, out)
        except ValueError as exc:
            print(f"[Stand] 인자 오류: {exc}", flush=True)
            return 2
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
