#!/usr/bin/env python3
"""E35 주행 1번: drive.py <구성 A|B1|B2|C1|C2|D|E|F|G> <seed> [벽시계 최대 초] [기록 이름]. 창 없이 전체를 켜고 웹에서 출동 → 임무가 끝나거나 시간이 되면 모두 끈다.
기록 ~/ares_logs/percep/<이름>/ (trace.csv, yolo.csv, perf.csv, maps.npz ...). 06:00 뒤에는 시작하지 않는다. 다른 Isaac 이 돌고 있으면 켜지 않는다 (끄지 않는다)."""
import os, signal, subprocess, sys, time
from pathlib import Path
R = Path(__file__).resolve().parents[4]; sys.path.insert(0, str(R / "int4")); K, seed = sys.argv[1:3]; MAX = float(sys.argv[3]) if len(sys.argv) > 3 else 1100; name = sys.argv[4] if len(sys.argv) > 4 else f"{K}_s{seed}"; L = Path.home() / "ares_logs/percep" / name
env = {**os.environ, "ROS_DOMAIN_ID": "102", "NOFILM": "1"}


def others():
    o = []
    for d in filter(str.isdigit, os.listdir("/proc")):
        try: a = open(f"/proc/{d}/cmdline").read().split("\0"); e = os.readlink(f"/proc/{d}/exe")
        except OSError: continue
        if "isaacsim/kit/" in e or (len(a) > 1 and "python" in a[0] and a[1].endswith("int4/run.py")): o.append((int(d), a[1][-60:] if len(a) > 1 else e))
    return o


def end(p, *plan):
    for s, w in plan:
        if p.poll() is not None: return
        try: os.killpg(p.pid, s)
        except ProcessLookupError: return
        try: p.wait(w)
        except subprocess.TimeoutExpired: pass


now = time.localtime(); assert not 6 <= now.tm_hour < 20, "06:00 이 지나 새 시뮬을 시작하지 않음"
if others(): sys.exit(f"다른 시뮬이 돌고 있음 (끄지 않고 그만둠): {others()}")
if L.exists(): sys.exit(f"{L} 이 이미 있음")
_, ppl, sp = subprocess.run([sys.executable, R / "int4/scenario.py", seed], capture_output=True, text=True).stdout.strip().split("|"); L.mkdir(parents=True); (L / "people.txt").write_text(ppl); (L / "spawns.txt").write_text(sp); (L / "percep.txt").write_text(K); (L / "commit.txt").write_text(subprocess.run(["git", "-C", R, "rev-parse", "HEAD"], capture_output=True, text=True).stdout)
go = lambda c, f: subprocess.Popen(["bash", "-c", c], stdout=open(L / f, "w"), stderr=subprocess.STDOUT, env=env, start_new_session=True, cwd=R)  # noqa: E731
ros = f"source /opt/ros/jazzy/setup.bash; source {R}/install/setup.bash; exec "; P = []
main = go(f"exec python3 int4/run.py --log {L} --note {L}/restarts.md --stack full --slam on --explorer scope --time-limit 600 --percep {K} --sim '--headless --lidar2 ray --spawns={sp} --people={ppl}'", "run.out")
try:
    t = time.time()
    while not (L / "up").exists():
        if main.poll() is not None or time.time() - t > 240: sys.exit("켜지 못함")
        time.sleep(1)
    P = [go(ros + f"python3 int4/tools/perf_log.py --out {L}/perf.csv", "perf.txt"), go(ros + f"python3 int4/slam_records/E30_scope/scripts/e30_log.py {L}", "e30.txt"), go(ros + f"python3 int4/tools/cam_rec.py {L}", "cam_rec.txt")]
    time.sleep(20)          # 지도 · Nav2 가 준비되기 전에 누르면 "준비 안 됨: 지도" 로 거절된다
    web = go(f"exec node int4/tools/web_driver.mjs {L} http://localhost:5175 {MAX:.0f} 1", "web.out")
    try: web.wait(MAX + 60)
    except subprocess.TimeoutExpired: end(web, (signal.SIGINT, 10), (signal.SIGKILL, 3))
finally:
    for p in P: end(p, (signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 3))
    end(main, (signal.SIGINT, 40), (signal.SIGTERM, 10), (signal.SIGKILL, 3)); time.sleep(2)
    nav = (L / "nav.log").read_text(errors="ignore") if (L / "nav.log").exists() else ""; print(name, "시작" if "임무 시작" in nav else "!! 출동 안 됨", "끝" if "임무 종료" in nav else "끝나지 않음", time.strftime("%T"), (L / "perf.txt").read_text().strip()[-160:] if (L / "perf.txt").exists() else "", "| 남은 시뮬", others(), flush=True)
