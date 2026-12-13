"""~/ares_logs/friction_check 의 데모 지형 결과 (A~D *.json) 와 병원 결과 (hospital/*_summary.json) 를 표로.

python3 isaacpjt/scripts/check/friction_report.py [--dir ~/ares_logs/friction_check] [--out report.md]
"""

import argparse
import glob
import json
import os

DEMO_ROWS = [("A", "원본 (1.45, 마찰 그대로)"), ("B", "속도만 1.0"), ("C", "마찰만"), ("D", "속도 1.0 + 마찰")]


def f(v, fmt="{:.2f}"):
    return "-" if v is None else fmt.format(v)


def demo_table(d):
    rows = []
    for key, name in DEMO_ROWS:
        p = os.path.join(d, f"{key}.json")
        if not os.path.exists(p):
            continue
        with open(p, encoding="utf-8") as fh:
            j = json.load(fh)
        rows.append((key, name, j))
    if not rows:
        return ""
    head = ("| | 조건 | 웨이포인트 | 명령 vx | 실제 vx (몸) | 비율 | 경로 속도 | 넘어짐 | 디딤 미끄러짐 m/발 | m/m (이동 1 m 당) |"
            " 미끄럼판 위 m/발 (속도) | 잔해 블록 위 m/발 (속도, 디딤 s) | 지형 위 m/발 (속도) |")
    lines = [head, "|" + "---|" * (head.count("|") - 1)]
    for key, name, j in rows:
        part = " (중간)" if j.get("partial") else ""
        lines.append(
            f"| {key}{part} | {name} | {j['waypoints']} | {f(j['mean_cmd_vx'])} | {f(j['mean_vx_body'])} | "
            f"{f(j['speed_ratio'])} | {f(j['path_speed'])} | {j['falls']} | {f(j['slip_per_foot_m'])} | "
            f"{f(j.get('slip_per_m'), '{:.3f}')} | {f(j.get('slip_slick_per_foot_m'))} ({f(j.get('slip_slick_speed_mps'))} m/s) | "
            f"{f(j.get('on_debris_slip_per_foot_m'))} ({f(j.get('on_debris_slip_speed_mps'))} m/s, "
            f"{f(j.get('on_debris_stance_s_per_foot'), '{:.1f}')} s) | "
            f"{f(j.get('on_terrain_slip_per_foot_m'))} ({f(j.get('on_terrain_slip_speed_mps'))} m/s) |")
    j0 = rows[0][2]
    notes = ["", "원래 마찰 (PhysX contact report 의 실제 material · USD 바인딩):"]
    of = j0.get("original_friction", {})
    seen = set()
    for kind, dd in (("발", of.get("feet", {})), ("바닥", of.get("floor", {}))):
        for path, info in dd.items():
            k = (kind, info["path"])
            if k in seen:
                continue
            seen.add(k)
            notes.append(f"- {kind} `{path}`: 정지 {info['static']:.2f} / 운동 {info['dynamic']:.2f} / "
                         f"combine {info['friction_combine']} ({info['path']})")
    notes.append("- 잔해 블록 (`/World/DynamicRubble/deb_*`, isaacsim DynamicCuboid 기본 material): 정지 0.2 / 운동 1.0")
    return "\n".join(lines + notes)


def hospital_table(d):
    ps = sorted(glob.glob(os.path.join(d, "hospital", "*_summary.json")))
    if not ps:
        return ""
    head = ("| 모터 | 마찰 | 직진 v (명령 0.5) | 휨° | 회전 비율 (명령 0.5) | 정지 60 s 밀림 m | 직진 중 디딤 미끄러짐 m/m |"
            " 정지 중 미끄러짐 m | 넘어짐 |")
    lines = [head, "|" + "---|" * (head.count("|") - 1)]
    for p in ps:
        with open(p, encoding="utf-8") as fh:
            j = json.load(fh)
        m = j["mean"]
        part = " (중간)" if j.get("partial") else ""
        lines.append(f"| {j['actuator']}{part} | {'켬' if j['friction'] == 'train' else '끔'} | {f(m.get('straight_v'))} | "
                     f"{f(m.get('veer_deg'), '{:+.1f}')} | {f(m.get('turn_ratio'))} | {f(m.get('idle_drift_m'), '{:.3f}')} | "
                     f"{f(m.get('slip_m_per_m'), '{:.3f}')} | {f(m.get('slip_stand_m'), '{:.3f}')} | {f(m.get('falls'), '{:.0f}')} |")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=os.path.expanduser("~/ares_logs/friction_check"))
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    parts = [t for t in (demo_table(a.dir), hospital_table(a.dir)) if t]
    text = "\n\n".join(parts) if parts else "결과 없음"
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as fh:
            fh.write(text + "\n")


if __name__ == "__main__":
    main()
