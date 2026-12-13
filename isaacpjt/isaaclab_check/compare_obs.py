"""관측값 맞대기: A (Isaac Lab Play) 와 B · C (브리지 --obs-dump) JSON 을 항목별로 비교한다.

출력: <dir>/obs_compare.md (표), obs_height_scan.png (187 히트맵 나란히), obs_joints.png (관절별), obs_series.png
사용: python3 compare_obs.py ~/ares_logs/obs_check A B C [B_nogate ...]
"""

import json
import os
import sys

import numpy as np

SEGMENTS = [("몸 속도 (lin_vel)", 0, 3), ("회전 속도 (ang_vel)", 3, 6), ("중력 (gravity)", 6, 9), ("명령 (command)", 9, 12),
            ("관절각 (joint_pos)", 12, 24), ("관절속도 (joint_vel)", 24, 36), ("직전 행동 (last_action)", 36, 48),
            ("높이 스캔 (height_scan)", 48, 235)]
SCAN_SHAPE = (11, 17)          # 행 = y (11), 열 = x (17), Isaac Lab GridPattern 순서 (x 가 빠름)


def load(d, name):
    with open(os.path.join(d, f"{name}.json"), encoding="utf-8") as fh:
        r = json.load(fh)
    r["obs"] = np.array(r["obs"], dtype=float)
    r["series"] = np.array(r["series"], dtype=float)
    return r


def fmt(v):
    return "[" + ", ".join(f"{x:+.3f}" for x in v) + "]"


def calf_mean(r):
    names = r["joint_names"]
    idx = [i for i, n in enumerate(names) if "calf" in n]
    return float(np.mean(np.array(r["joint_pos"])[idx]))


def window(r, t0, t1, col):
    s = r["series"]
    m = (s[:, 0] >= t0) & (s[:, 0] <= t1)
    return s[m][:, col]


def main():
    d = os.path.expanduser(sys.argv[1])
    names = sys.argv[2:]
    R = {n: load(d, n) for n in names}
    ref = R[names[0]]
    L = []
    L.append(f"# 관측값 맞대기 (정책 ~/hf_policy/policy.pt, 평지, 명령 0, t = {ref['t']:.2f} s)\n")
    L.append("| 이름 | 출처 | 모델 | 모터 | 마찰 | 서 있기 게이트 | 고정 |\n|---|---|---|---|---|---|---|")
    for n, r in R.items():
        L.append(f"| {n} | {r['source']} | {r['asset']} | {r['actuator']} | {r['friction']} | "
                 f"{r.get('stand_gate', '-')} | {r.get('override') or '-'} |")
    L.append("\n## 항목별 차이 (기준 " + names[0] + ")\n")
    head = "| 항목 | 개수 | " + " | ".join(f"{n} 값 (평균)" for n in names) + " | " + \
        " | ".join(f"{n}−{names[0]} 최대 |차| · RMS" for n in names[1:]) + " |"
    L.append(head)
    L.append("|" + "---|" * (2 + len(names) + len(names) - 1))
    for label, a, b in SEGMENTS:
        row = f"| {label} | {b - a} | " + " | ".join(f"{R[n]['obs'][a:b].mean():+.3f}" for n in names) + " | "
        diffs = []
        for n in names[1:]:
            dv = R[n]["obs"][a:b] - ref["obs"][a:b]
            diffs.append(f"{np.abs(dv).max():.3f} · {np.sqrt((dv ** 2).mean()):.3f}")
        L.append(row + " | ".join(diffs) + " |")
    L.append("\n## 3 개짜리 항목 값\n")
    L.append("| 항목 | " + " | ".join(names) + " |\n|---|" + "---|" * len(names))
    for label, a, b in SEGMENTS[:4]:
        L.append(f"| {label} | " + " | ".join(fmt(R[n]["obs"][a:b]) for n in names) + " |")
    jn = ref["joint_names"]
    for label, a in (("관절각 obs (q − 기본)", 12), ("관절속도 obs", 24), ("직전 행동 obs", 36)):
        L.append(f"\n## {label}, 관절별\n")
        L.append("| 관절 | " + " | ".join(names) + " | " + " | ".join(f"{n}−{names[0]}" for n in names[1:]) +
                 " |\n|---|" + "---|" * (2 * len(names) - 1))
        for j, jname in enumerate(jn):
            vals = [R[n]["obs"][a + j] for n in names]
            L.append(f"| {jname} | " + " | ".join(f"{v:+.3f}" for v in vals) + " | " +
                     " | ".join(f"{v - vals[0]:+.3f}" for v in vals[1:]) + " |")
    L.append("\n## 자세 (t 시점 / 2~10 s 평균)\n")
    L.append("| 이름 | 몸 높이 t | 몸 높이 2~10 s | 무릎(calf) 평균 t [rad] | 기본자세 calf | 높이 스캔 평균 |"
             "\n|---|---|---|---|---|---|")
    for n, r in R.items():
        idx = [i for i, x in enumerate(r["series_cols"]) if "calf" in x]
        calf_series = r["series"][(r["series"][:, 0] >= 2.0)][:, idx].mean()
        dflt = np.mean([v for v, x in zip(r["default_pos"], r["joint_names"]) if "calf" in x])
        L.append(f"| {n} | {r['base_height']:.3f} | {window(r, 2, 10, 1).mean():.3f} | {calf_mean(r):+.3f} "
                 f"(2~10 s {calf_series:+.3f}) | {dflt:+.3f} | {r['obs'][48:].mean():+.3f} |")
    md = os.path.join(d, "obs_compare.md")
    with open(md, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L) + "\n")
    print("\n".join(L))

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    scans = [R[n]["obs"][48:].reshape(SCAN_SHAPE) for n in names]
    vmin = min(s.min() for s in scans)
    vmax = max(s.max() for s in scans)
    fig, axes = plt.subplots(1, len(names) + len(names) - 1, figsize=(3.6 * (2 * len(names) - 1), 3.0))
    for ax, n, s in zip(axes, names, scans):
        im = ax.imshow(s, origin="lower", vmin=vmin, vmax=vmax, cmap="viridis")
        ax.set_title(f"{n} height_scan\nmean {s.mean():+.3f}")
        ax.set_xlabel("x (17, back→front)")
        ax.set_ylabel("y (11)")
        fig.colorbar(im, ax=ax, shrink=0.8)
    for ax, n, s in zip(axes[len(names):], names[1:], scans[1:]):
        dv = s - scans[0]
        m = max(abs(dv).max(), 1e-3)
        im = ax.imshow(dv, origin="lower", vmin=-m, vmax=m, cmap="RdBu_r")
        ax.set_title(f"{n} − {names[0]}")
        fig.colorbar(im, ax=ax, shrink=0.8)
    fig.tight_layout()
    fig.savefig(os.path.join(d, "obs_height_scan.png"), dpi=110)

    fig, axes = plt.subplots(1, 3, figsize=(16, 4))
    x = np.arange(12)
    w = 0.8 / len(names)
    for ax, (label, a) in zip(axes, (("joint_pos (q - default)", 12), ("joint_vel", 24), ("last_action", 36))):
        for k, n in enumerate(names):
            ax.bar(x + k * w, R[n]["obs"][a:a + 12], w, label=n)
        ax.set_xticks(x + w * (len(names) - 1) / 2, [j.replace("_joint", "") for j in jn], rotation=60)
        ax.set_title(label)
        ax.axhline(0, color="k", lw=0.5)
    axes[0].legend()
    fig.tight_layout()
    fig.savefig(os.path.join(d, "obs_joints.png"), dpi=110)

    fig, axes = plt.subplots(1, 2, figsize=(12, 3.6))
    for n, r in R.items():
        s = r["series"]
        idx = [i for i, c in enumerate(r["series_cols"]) if "calf" in c]
        axes[0].plot(s[:, 0], s[:, 1], label=n)
        axes[1].plot(s[:, 0], s[:, idx].mean(axis=1), label=n)
    axes[0].set_title("base height [m]")
    axes[1].set_title("mean calf angle [rad]")
    for ax in axes:
        ax.set_xlabel("t [s]")
        ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(d, "obs_series.png"), dpi=110)
    print(f"\n저장: {md}, obs_height_scan.png, obs_joints.png, obs_series.png")


if __name__ == "__main__":
    main()
