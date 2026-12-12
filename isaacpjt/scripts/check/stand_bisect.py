#!/usr/bin/env python3
"""정지 측정, 빠른 순서: ① 수정 전 → ② 전부 켜기 → (합격이면) ③ 절반씩 꺼 보며 최소 조합 찾기. 표는 RESULT.md.

  python3 isaacpjt/scripts/check/stand_bisect.py [--out ~/ares_logs/bridge_fix] [--max-runs 40]
(a) 정지 게이트 제거는 탐색에서 끄지 않는다: 게이트를 켜면 정책이 아니라 기본 관절각으로 서 있는 것이라 비교가 안 된다.
최소 조합 = 남은 항목을 하나라도 더 끄면 불합격 (ddmin). 마지막에 다른 위치에서 한 번 더 확인한다.
종료 코드: 0 최소 조합 확정 · 확인 합격, 2 전부 켜도 불합격, 3 GPU 사용 중, 4 측정 실패 (결과 없음),
          5 횟수 제한, 6 다른 위치 확인 불합격
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stand_check as sc  # noqa: E402

BASE = {"b": (["--match-train-friction"], "발 마찰 0.8/0.6"), "c": (["--control-loop", "post"], "물리 직후 관측"),
        "d": (["--actuator", "dcmotor"], "DCMotor")}
E_NAME = dict(sc.E_ITEMS)
ITEMS = list(BASE) + list(E_NAME)
CONFIRM_SPAWN = "-6.0,10.0,3.1416"


class MeasureError(RuntimeError):
    pass


def opts_for(items):
    o = [x for k in BASE if k in items for x in BASE[k][0]]
    e = [k for k in E_NAME if k in items]
    return o + (["--match-train", ",".join(e)] if e else [])


def label(k):
    if k in BASE:
        return f"({k}) {BASE[k][1]}"
    return f"(e{list(E_NAME).index(k) + 1}) {E_NAME[k]}"


def ddmin(items, test):
    """test(전체) 가 참일 때, 하나라도 빼면 거짓이 되는 부분집합. test 는 빠진 항목을 '끈' 조합을 받는다."""
    cur, n = list(items), 2
    while cur:
        n = min(n, len(cur))
        size = -(-len(cur) // n)
        chunks = [cur[i:i + size] for i in range(0, len(cur), size)]
        for ch in chunks:
            rest = [k for k in cur if k not in ch]
            if test(rest):
                cur, n = rest, max(n - 1, 2)
                break
        else:
            if n >= len(cur):
                break
            n = min(len(cur), n * 2)
    return cur


class Session:
    def __init__(self, out, args, runner=None):
        self.out, self.args, self.rows, self.cache = out, args, [], {}
        self.status, self.runner = "측정 중", runner or self._isaac

    def _isaac(self, key, opts):
        for _ in range(12):
            if not sc.busy():
                break
            time.sleep(10)
        else:
            raise MeasureError(f"다른 Isaac · 학습이 GPU 를 쓰는 중: {sc.busy()[:200]}")
        t = time.time()
        if not sc.run(key, opts, self.out, self.args):
            raise MeasureError(f"{key} 결과 없음 ({self.out}/{key}.log)")
        with open(os.path.join(self.out, f"{key}.json"), encoding="utf-8") as fh:
            m = sc.metrics(json.load(fh))
        with open(os.path.join(self.out, f"physx_{key}.json"), encoding="utf-8") as fh:
            rep = json.load(fh)
        m["mass"], m["links"], m["wall_s"] = rep["runtime"].get("total_mass", "-"), rep["links"], time.time() - t
        if rep["not_applied"]:
            m["checks"]["설정 적용"] = False
        time.sleep(5)
        return m

    def measure(self, key, name, opts):
        m = self.runner(key, opts)
        ok = all(m["checks"].values())
        self.rows.append((key, name, m, ok))
        self.render()
        print(f"[Bisect] {key} {name}: {'합격' if ok else '불합격'} std {m['calf_std']:.3f} 높이 {m['height']:.3f} "
              f"yaw {m['yaw_max']:.1f} 넘어짐 {m['falls']}", flush=True)
        return ok

    def test(self, items):
        k = tuple(x for x in ITEMS if x in items)
        if k not in self.cache:
            if len(self.rows) >= self.args.max_runs:
                raise StopIteration
            off = [x for x in ITEMS if x not in k]
            name = "끔: " + ", ".join(label(x) for x in off) if len(off) <= len(k) else \
                "켬: (a), " + ", ".join(label(x) for x in k) if k else "켬: (a) 만"
            self.cache[k] = self.measure(f"bisect_{len(self.cache):02d}", name, opts_for(k))
        return self.cache[k]

    def render(self):
        L = ["# 브리지 수정 정지 측정 (빠른 순서)", "", f"**상태:** {self.status} (갱신 {time.strftime('%Y-%m-%d %H:%M')})", "",
             "bare 장면, cmd = 0, 시뮬레이션 30 초, 처음 2 초 제외. 합격: 종아리 std ≤ 0.05 (다리별 std 평균), 몸 높이 0.30~0.31 m,"
             " yaw 최대 벗어남 ≤ 5°, 넘어짐 0.", "",
             "| # | 조건 | 종아리 std (평균 / 최대) | 몸 높이 평균 / 최저 [m] | yaw 최대 [°] | 넘어짐 | 링크 / 총 질량 [kg] | 판정 |",
             "|---|---|---|---|---|---|---|---|"]
        for key, name, m, ok in self.rows:
            bad = ", ".join(k for k, v in m["checks"].items() if not v)
            L.append(f"| {key} | {name} | {m['calf_std']:.3f} / {m['calf_std_max']:.3f} | {m['height']:.3f} / {m['height_min']:.3f} | "
                     f"{m['yaw_max']:.1f} | {m['falls']} | {m.get('links', '-')} / {m.get('mass', '-')} | "
                     f"{'합격' if ok else f'불합격 ({bad})'} |")
        L += ["", "기준 (Isaac Lab, 10 초): 종아리 std 0.027, 몸 높이 0.310 m.", ""]
        with open(os.path.join(self.out, "RESULT.md"), "w", encoding="utf-8") as fh:
            fh.write("\n".join(L))

    def finish(self, status, code):
        self.status = status
        self.render()
        print(f"[Bisect] {status}", flush=True)
        return code

    def plan(self):
        try:
            self.measure("base", "① 수정 전 (정지 게이트 켬)", ["--stand-gate"])
            ok = self.measure("all", "② 전부 켬: (a)~(d) + (e1)~(e9)", opts_for(ITEMS))
            if not ok:
                return self.finish("② 전부 켜도 불합격 → 탐색 안 함, v2 학습 전환 검토", 2)
            self.cache[tuple(ITEMS)] = True
            best = ddmin(ITEMS, self.test)
            names = ", ".join(["(a) 정지 게이트 제거"] + [label(k) for k in best])
            cmd = " ".join(opts_for(best)) or "(옵션 없음)"
            self.args.spawn = CONFIRM_SPAWN
            good = self.measure("confirm", "최소 조합을 다른 위치에서 확인", opts_for(best))
            return self.finish(f"최소 조합 확정: {names}. 옵션 `{cmd}`. 다른 위치 확인 {'합격' if good else '불합격'}", 0 if good else 6)
        except StopIteration:
            return self.finish(f"측정 {self.args.max_runs} 회 제한에 걸려 멈춤 (최소 조합 미확정)", 5)
        except MeasureError as exc:
            return self.finish(f"측정 실패로 멈춤: {exc}", 4)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="~/ares_logs/bridge_fix")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--spawn", default="-4.8,4.0,0.0")
    ap.add_argument("--policy", default="")
    ap.add_argument("--timeout", type=float, default=600.0)
    ap.add_argument("--max-runs", type=int, default=40)
    args = ap.parse_args()
    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)
    return Session(out, args).plan()


if __name__ == "__main__":
    sys.exit(main())
