#!/usr/bin/env python3
"""두 대 주행 시험 기록: 목표마다 도착 여부, RTF, 넘어짐 횟수 (시스템 ROS 2 Jazzy, 읽기만 하고 명령은 보내지 않는다).

  python3 src/ares_planning/tools/demo_monitor.py --dir ~/ares_logs/demo/latest --robots robot1,robot2   # 기록 (Ctrl+C 로 끝)
  python3 src/ares_planning/tools/demo_monitor.py --dir ~/ares_logs/demo/latest --summary               # 표 → RESULT.md

--dir 안의 파일: goals.csv (목표마다 한 줄), status.csv (5 s 마다), bridge.log · perf.csv (브리지가 씀, 넘어짐 · 성능).
"""
import argparse
import csv
import math
import os
import re
import sys
import time

FALL = re.compile(r"\[Multi\] (\S+) 넘어짐 #(\d+): t=([\d.]+)s pos=\(([^)]*)\)")
GOAL_COLS = ["robot", "n", "time", "goal_x", "goal_y", "start_x", "start_y", "result", "wall_s", "sim_s", "end_x", "end_y",
             "dist_m", "falls"]


def read_falls(path):
    """브리지 로그 → [(로봇, 횟수, sim 시각, 위치)]"""
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8", errors="replace") as fh:
        return [(m[1], int(m[2]), float(m[3]), m[4]) for m in map(FALL.search, fh) if m]


def record(d, robots):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("demo_monitor")
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    st = {r: {"pos": None, "goal": None, "n": 0, "status": "-"} for r in robots}
    sim = {"t": None, "w0": None, "t0": None}
    log = os.path.join(d, "bridge.log")
    gf = open(os.path.join(d, "goals.csv"), "a", newline="", encoding="utf-8")
    sf = open(os.path.join(d, "status.csv"), "a", newline="", encoding="utf-8")
    gw, sw = csv.writer(gf), csv.writer(sf)
    if gf.tell() == 0:
        gw.writerow(GOAL_COLS)
    if sf.tell() == 0:
        sw.writerow(["time", "sim_s", "rtf"] + [f"{r}_{k}" for r in robots for k in ("x", "y", "status", "falls")])

    def falls(r):
        return sum(1 for f in read_falls(log) if f[0] == r)

    def close(r, result):
        s, now = st[r], time.monotonic()
        g = s["goal"]
        if g is None:
            return
        x, y = s["pos"] or (math.nan, math.nan)
        dist = math.hypot(x - g["x"], y - g["y"])
        nf = falls(r) - g["falls"]
        gw.writerow([r, s["n"], g["time"], g["x"], g["y"], *g["start"], result, round(now - g["w"], 1),
                     round((sim["t"] or 0) - (g["sim"] or 0), 1), round(x, 2), round(y, 2), round(dist, 2), nf])
        gf.flush()
        print(f"[기록] {r} 목표 {s['n']} ({g['x']:.1f}, {g['y']:.1f}): {result}, {now - g['w']:.0f} s, "
              f"목표까지 {dist:.2f} m, 넘어짐 {nf}", flush=True)
        s["goal"] = None

    def on_goal(r):
        def cb(m):
            close(r, "새 목표로 바뀜")
            s = st[r]
            s["n"] += 1
            p = m.pose.position
            x, y = s["pos"] or (math.nan, math.nan)
            s["goal"] = {"x": round(p.x, 2), "y": round(p.y, 2), "w": time.monotonic(), "sim": sim["t"],
                         "start": (round(x, 2), round(y, 2)), "time": time.strftime("%H:%M:%S"), "falls": falls(r),
                         "live": False}
            print(f"[기록] {r} 목표 {s['n']} 받음: ({p.x:.2f}, {p.y:.2f})", flush=True)
        return cb

    def on_status(r):
        def cb(m):
            s = st[r]
            s["status"] = m.data
            if s["goal"] is None:
                return
            if m.data in ("PLANNING", "FOLLOWING"):
                s["goal"]["live"] = True          # 이 목표의 상태가 시작됨 (그 전 ARRIVED 는 지난 목표 것)
            elif m.data == "NO_PATH" or (m.data in ("ARRIVED", "FAILED") and s["goal"]["live"]):
                close(r, {"ARRIVED": "도착", "FAILED": "실패", "NO_PATH": "경로 없음"}[m.data])
        return cb

    def on_odom(r):
        def cb(m):
            st[r]["pos"] = (m.pose.pose.position.x, m.pose.pose.position.y)
        return cb

    def on_clock(m):
        sim["t"] = m.clock.sec + m.clock.nanosec * 1e-9

    def tick():
        now = time.monotonic()
        if sim["t"] is None:
            print("[기록] /clock 을 기다리는 중 (브리지가 아직 안 떴거나 ROS_DOMAIN_ID 가 다름)", flush=True)
            return
        rtf = (sim["t"] - sim["t0"]) / (now - sim["w0"]) if sim["w0"] else math.nan
        sim["w0"], sim["t0"] = now, sim["t"]
        row = [time.strftime("%H:%M:%S"), round(sim["t"], 2), round(rtf, 3)]
        for r in robots:
            x, y = st[r]["pos"] or (math.nan, math.nan)
            row += [round(x, 2), round(y, 2), st[r]["status"], falls(r)]
        sw.writerow(row)
        sf.flush()
        print(f"[기록] RTF {rtf:.2f}  " + "  ".join(
            f"{r} ({row[3 + 4 * i]}, {row[4 + 4 * i]}) {row[5 + 4 * i]} 넘어짐 {row[6 + 4 * i]}" for i, r in enumerate(robots)),
            flush=True)

    for r in robots:
        node.create_subscription(PoseStamped, f"/{r}/goal_pose", on_goal(r), 10)
        node.create_subscription(String, f"/{r}/plan_status", on_status(r), latched)
        node.create_subscription(Odometry, f"/{r}/odom", on_odom(r), qos_profile_sensor_data)
    node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
    node.create_timer(5.0, tick)
    print(f"[기록] 시작 → {d} (Ctrl+C 로 끝)", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    for r in robots:
        close(r, "진행 중 종료")
    gf.close()
    sf.close()
    rclpy.try_shutdown()


def rows(path):
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def summary(d):
    goals, status, perf = (rows(os.path.join(d, f)) for f in ("goals.csv", "status.csv", "perf.csv"))
    L = [f"# 두 대 주행 시험 결과 ({os.path.basename(os.path.realpath(d))})", "",
         "| 로봇 | 번호 | 시각 | 출발 | 목표 | 결과 | 걸린 시간 [s] | 목표까지 [m] | 넘어짐 |", "|---|---|---|---|---|---|---|---|---|"]
    for g in goals:
        L.append(f"| {g['robot']} | {g['n']} | {g['time']} | ({g['start_x']}, {g['start_y']}) | ({g['goal_x']}, {g['goal_y']}) | "
                 f"{g['result']} | {g['wall_s']} | {g['dist_m']} | {g['falls']} |")
    L += ["", "| 로봇 | 목표 수 | 도착 | 넘어짐 (전체) |", "|---|---|---|---|"]
    fl = read_falls(os.path.join(d, "bridge.log"))
    names = [k[:-len("_status")] for k in (status[0] if status else {}) if k.endswith("_status")]
    for r in names or sorted({g["robot"] for g in goals}):
        mine = [g for g in goals if g["robot"] == r]
        L.append(f"| {r} | {len(mine)} | {sum(g['result'] == '도착' for g in mine)} | {sum(f[0] == r for f in fl)} |")
    v = [float(p["rtf"]) for p in perf]
    if v:
        m = lambda k: sum(float(p[k]) for p in perf if p.get(k)) / len(perf)  # noqa: E731
        L += ["", f"RTF (브리지 {float(perf[0]['wall_s']):.0f} s 마다, {len(v)} 줄): 평균 {sum(v) / len(v):.3f}, 최소 {min(v):.3f}, "
              f"최대 {max(v):.3f}. 프레임 {m('loop_mean_ms'):.1f} ms (정책 {m('policy_mean_ms'):.2f}, PhysX {m('physx_mean_ms'):.2f})"]
    for f in fl:
        L.append(f"- 넘어짐: {f[0]} #{f[1]}, sim {f[2]} s, 위치 ({f[3]})")
    text = "\n".join(L) + "\n"
    with open(os.path.join(d, "RESULT.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    print(text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", default="~/ares_logs/demo/latest")
    ap.add_argument("--robots", default="robot1,robot2")
    ap.add_argument("--summary", action="store_true", help="기록된 파일로 표만 만든다")
    a = ap.parse_args()
    d = os.path.realpath(os.path.expanduser(a.dir))
    if not os.path.isdir(d):
        sys.exit(f"기록 폴더가 없습니다: {d} (터미널 1 의 브리지를 먼저 실행)")
    summary(d) if a.summary else record(d, [r.strip() for r in a.robots.split(",") if r.strip()])


if __name__ == "__main__":
    main()
