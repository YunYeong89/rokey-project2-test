"""~/ares_logs/policy_check/*_summary.json 을 한 표 (markdown) 로 모은다.

python3 isaacpjt/isaaclab_check/compare_policy_check.py [DIR] [--out report.md]
Isaac Lab 공식 (isaaclab_*) 을 먼저, 그다음 병원 브리지 조합을 이름 순으로.
"""

import argparse
import glob
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gait_metrics import format_table  # noqa: E402


def load(d):
    rows = []
    for p in sorted(glob.glob(os.path.join(d, "*_summary.json"))):
        with open(p, encoding="utf-8") as f:
            j = json.load(f)
        rows.append(j)
    rows.sort(key=lambda j: (not j["label"].startswith("isaaclab"), j["label"]))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir", nargs="?", default=os.path.expanduser("~/ares_logs/policy_check"))
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    rows = load(a.dir)
    if not rows:
        print("결과 없음", a.dir)
        return 1
    cond = ["| 이름 | 로봇 모델 | 모터 | 마찰 | 바닥 | 대수 |", "|---|---|---|---|---|---|"]
    for j in rows:
        cond.append(f"| {j['label']} | {j.get('asset', '')} | {j.get('actuator', '')} | {j.get('friction', '')} | "
                    f"{j.get('floor', '')} | {j['mean'].get('robots', '')} |")
    text = "\n".join(cond) + "\n\n" + format_table([(j["label"], j["mean"]) for j in rows]) + "\n"
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            f.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
