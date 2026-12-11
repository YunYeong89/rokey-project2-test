#!/usr/bin/env python3
"""라이다 한 장을 PNG 로 (위에서 본 그림, Isaac world 좌표).

  # 브리지의 --lidar-dump 파일 (거리 + 맞은 prim): 맞은 대상별 색 (다른 로봇 · I빔 · 바닥 · 그 밖)
  python3 src/ares_planning/tools/scan_png.py --dump ~/ares_logs/lidar/scan_scout_00012.00.json --out scout.png
  # 실행 중인 토픽 한 장 (prim 정보 없음): odom 으로 world 좌표에 놓는다
  ROS_DOMAIN_ID=102 python3 src/ares_planning/tools/scan_png.py --topic /scout/scan --out scout.png

출력 한 줄 요약 (JSON): 점 개수, 맞은 대상별 개수, 최소 거리와 방향, 바닥 (Floor/Ground) 에 맞은 레이 수.
"""
import argparse
import json
import math
import sys


def classify(path):
    p = (path or "").lower()
    if "/go2_" in p:
        return "robot"
    if "ibeam" in p:
        return "ibeam"
    if "floor" in p or "ground" in p:
        return "floor"
    return "other" if p else "unknown"


COLORS = {"robot": "#f2a33a", "ibeam": "#e8443a", "floor": "#a020f0", "other": "#4c9aff", "unknown": "#4c9aff"}


def from_dump(path):
    d = json.load(open(path))
    hits = d.get("hits") or [""] * len(d["ranges"])
    return d, [(r, h) for r, h in zip(d["ranges"], hits)]


def from_topic(topic, timeout):
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    ns = topic.strip("/").split("/")[0]
    rclpy.init()
    node = rclpy.create_node("scan_png")
    got = {}
    node.create_subscription(LaserScan, topic, lambda m: got.setdefault("scan", m), 10)
    node.create_subscription(Odometry, f"/{ns}/odom", lambda m: got.__setitem__("odom", m), 10)
    import time
    t0 = time.monotonic()
    while ("scan" not in got or "odom" not in got) and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    if "scan" not in got or "odom" not in got:
        raise SystemExit(f"{topic} 또는 /{ns}/odom 을 {timeout} s 안에 받지 못함 (ROS_DOMAIN_ID 확인)")
    s, o = got["scan"], got["odom"].pose.pose
    q = o.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    d = {"ns": ns, "sim_time": s.header.stamp.sec + s.header.stamp.nanosec * 1e-9,
         "pose": [o.position.x, o.position.y, yaw], "angle_min": s.angle_min, "angle_increment": s.angle_increment,
         "range_min": s.range_min, "range_max": s.range_max, "frame_id": s.header.frame_id,
         "lidar_height": None}
    rows = []
    for r in s.ranges:
        rows.append((float(r) if math.isfinite(r) else (None if r > 0 else -1.0), ""))
    node.destroy_node()
    rclpy.shutdown()
    return d, rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--dump", help="브리지 --lidar-dump JSON")
    src.add_argument("--topic", help="LaserScan 토픽 (예: /scout/scan)")
    ap.add_argument("--out", required=True, help="PNG 경로")
    ap.add_argument("--timeout", type=float, default=10.0)
    ap.add_argument("--title", default="")
    ap.add_argument("--map", default="", help="(선택) map_server yaml: 배경으로 지도 그리기")
    args = ap.parse_args()

    d, rows = from_dump(args.dump) if args.dump else from_topic(args.topic, args.timeout)
    x0, y0, yaw = d["pose"]
    pts = {k: [] for k in COLORS}
    counts = {k: 0 for k in COLORS}
    near = (math.inf, None, "")
    n_valid = 0
    for i, (r, h) in enumerate(rows):
        if r is None or r < 0:
            continue
        n_valid += 1
        a = d["angle_min"] + i * d["angle_increment"]
        k = classify(h)
        counts[k] += 1
        pts[k].append((x0 + r * math.cos(yaw + a), y0 + r * math.sin(yaw + a)))
        if r < near[0]:
            near = (r, math.degrees(a), h)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 7), dpi=110)
    if args.map:
        try:
            import yaml
            from PIL import Image
            import os
            m = yaml.safe_load(open(args.map))
            img = Image.open(os.path.join(os.path.dirname(args.map), m["image"]))
            res, (ox, oy, _) = m["resolution"], m["origin"]
            ax.imshow(img, cmap="gray", extent=[ox, ox + img.width * res, oy, oy + img.height * res], alpha=0.45)
        except Exception as e:  # noqa: BLE001
            print(f"지도 배경 생략: {e}", file=sys.stderr)
    labels = {"robot": "다른 로봇", "ibeam": "I빔", "floor": "바닥", "other": "벽·물체", "unknown": "(prim 정보 없음)"}
    try:
        plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    except Exception:  # noqa: BLE001
        pass
    for k, p in pts.items():
        if p:
            ax.scatter([q[0] for q in p], [q[1] for q in p], s=6, c=COLORS[k], label=f"{labels[k]} {len(p)}")
    ax.plot([x0], [y0], marker="o", ms=7, c="k")
    ax.plot([x0, x0 + 0.8 * math.cos(yaw)], [y0, y0 + 0.8 * math.sin(yaw)], c="k", lw=1.5)
    R = 6.0
    ax.set_xlim(x0 - R, x0 + R)
    ax.set_ylim(y0 - R, y0 + R)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    h = d.get("lidar_height")
    ax.set_title(args.title or f"/{d['ns']}/scan  t={d['sim_time']:.2f}s"
                 + (f"  lidar {h:.2f} m" if h is not None else "") + f"  ({x0:.2f}, {y0:.2f}, {math.degrees(yaw):.0f}°)",
                 fontsize=10)
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(args.out)
    print(json.dumps({"out": args.out, "ns": d["ns"], "valid": n_valid, "rays": len(rows), "counts": counts,
                      "nearest_m": None if near[1] is None else round(near[0], 3),
                      "nearest_deg": None if near[1] is None else round(near[1], 1), "nearest_hit": near[2]},
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
