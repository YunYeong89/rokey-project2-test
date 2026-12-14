#!/usr/bin/env python3
"""int4 전체를 띄우고 지켜본다. 하나가 죽으면 다시 띄우고 NIGHT_LOG.md 에 적는다 (tmux 안에서 실행). Ctrl+C 로 모두 끈다.

    int4/run.py --log ~/ares_media/int4/logs/run1 [--stack sim|walk|explore|nav|full] [--people "x,y,yaw;..."] [--lidar2 ray] ...
환경변수: ROS_DOMAIN_ID, ISAACSIM_DIR, YOLO_PY (ultralytics 있는 python), YOLO_WEIGHTS, WEB_PORT
"""
import argparse, os, shlex, signal, subprocess, sys, time
from pathlib import Path

H = Path(__file__).resolve().parent; R = H.parent; E = os.environ
ap = argparse.ArgumentParser(); ap.add_argument("--log", required=True); ap.add_argument("--stack", default="full", choices=("sim", "explore", "nav", "full")); ap.add_argument("--sim", default="--headless", help="sim_2robots.py 인자")
ap.add_argument("--slam", default="off", choices=("off", "shadow", "on"), help="slam_toolbox: shadow = 옆에서 지도만 만들고 비교 (기존 지도 · TF 에 영향 없음), on = SLAM 지도와 위치로 실제 주행"); ap.add_argument("--explorer", default="legacy", choices=("legacy", "scope"), help="정찰로봇이 갈 곳을 고르는 방식: legacy = 지금 그대로, scope = int4/scope_explorer.py"); ap.add_argument("--area", default="part", choices=("part", "full"), help="part = 로비 둘레 (지금까지와 같음), full = 병원 전체 (약 76 x 42 m)"); ap.add_argument("--yolo", default="recall", choices=("recall", "base"), help="recall = 팀원이 12/14 에 다시 학습한 사람 찾기 가중치 (test1), base = 학습 전 yolo11n"); ap.add_argument("--imgsz", default="640", help="YOLO 에 넣는 그림 크기 (recall 은 640 으로 학습)"); ap.add_argument("--max-vx", default="1.0"); ap.add_argument("--wall-side", default="left"); ap.add_argument("--time-limit", default="0", help="임무 제한 시간 [s]. 0 = 제한 없음"); ap.add_argument("--side", default="off", choices=("off", "fov120"), help="옆 사람 지나침 줄이기 (E25): off = 지금 그대로, fov120 = 앞 카메라를 120도로 (본 곳 칠하기는 --explorer scope 에만 반영)"); ap.add_argument("--percep", default="off", choices=("off", "A", "B1", "B2", "C1", "C2", "D", "E", "F", "G"), help="E35 사람 찾는 방법 비교 (int4/slam_records/E35_perception). off = 지금 그대로"); ap.add_argument("--note", default=str(R / "NIGHT_LOG.md")); A = ap.parse_args()


def weights(kind):
    """가중치 파일 자리. 새로 학습한 것은 저장소에 또 넣지 않고 origin/test1 에서 꺼내 ~/ares_models 에 둔다"""
    if kind == "base": return str(R / "yolo11n.pt")
    f = Path.home() / "ares_models/go2_person_yolo11n_recall.pt"
    if not f.exists():
        b = subprocess.run(["git", "-C", str(R), "show", "origin/test1:isaacpjt/models/" + f.name], capture_output=True)
        if b.returncode: sys.exit(f"{f} 가 없고 origin/test1 에서도 꺼내지 못함 (git fetch origin 뒤 다시, 또는 --yolo base): {b.stderr.decode()[:200]}")
        f.parent.mkdir(exist_ok=True); f.write_bytes(b.stdout)
    return str(f)


D = Path(A.log).expanduser(); D.mkdir(parents=True, exist_ok=True); DOM = E.get("ROS_DOMAIN_ID", "102"); ISAAC = E.get("ISAACSIM_DIR", str(Path.home() / "isaacsim"))
YPY = E.get("YOLO_PY", str(Path.home() / "yolo_venv/bin/python")); YW = E.get("YOLO_WEIGHTS") or weights(A.yolo); WEB = E.get("WEB_PORT", "5175")
if A.area == "full" and "--lidar1" not in A.sim: A.sim += " --lidar1 ray"      # RTX 라이다는 되돌아오지 않은 빛을 빈칸으로 봐서 벽 너머까지 빈 땅으로 찍는다
if A.area == "full" and "--lidar2" not in A.sim: A.sim += " --lidar2 ray"
PK = A.percep
if PK != "off": A.sim += " --people-solid" + (" --cam-fov 120" if PK in "ADEF" else "") + (f" --rig {PK[0] if PK[0] == 'C' else PK}" if PK[0] in "BCDG" else "")
if A.side == "fov120": A.sim += " --cam-fov 120"
AREA = {"part": "", "full": " INT4_BOUNDS=-48.2,26.8,-4.2,36.8 INT4_MAP=-52,30,-8,40"}[A.area]      # 탐색 범위, 지도 범위 (x최소,x최대,y최소,y최대)
ros = f"source /opt/ros/jazzy/setup.bash; source {R}/install/setup.bash; export ROS_DOMAIN_ID={DOM} INT4_OUT={D} OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2{AREA}{f' INT4_PERCEP={PK}' if PK != 'off' else ''}; exec "
isaac = (f"unset AMENT_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH; export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH={ISAAC}/exts/isaacsim.ros2.bridge/jazzy/lib "
         f"ROS_DOMAIN_ID={DOM} ARES_REC_CTL={D}/rec.ctl; exec {ISAAC}/python.sh ")
fused = " -r /map:=/map_fused" if A.slam == "on" else ""          # on: 탐색기 · 관제 다리 (→ Nav2, 웹) 는 SLAM 지도 + 깊이 장애물을 합친 지도를 쓴다
st = " --ros-args -p use_sim_time:=true"; t1 = f"python3 {H}/t1_nodes.py "; cam = "--depth-topic {d} --camera-info-topic /robot1/camera/camera_info"
C = {"sim": isaac + f"{H}/sim_2robots.py --trace {D}/trace.csv {shlex.join(shlex.split(A.sim))}" + (" --area full" if A.area == "full" else "") + (" --slam-scan" if A.slam != "off" else "")}
if A.stack in ("explore", "full"):
    C |= {"filter": ros + f"python3 {H}/robot_filter.py" + (" --flat" + " robot1" * ("--lidar1 ray" in A.sim) + " robot2" * ("--lidar2 ray" in A.sim) if "ray" in A.sim else "") + (" --slam" if A.slam != "off" else "") + (f" --rig {PK}" if PK != "off" else "") + st,
          "mapper": ros + t1 + "mapper " + ("--slam-on " if A.slam == "on" else "") + cam.format(d="/robot1/depth_map") + " --scan-topic /robot1/scan_map --odom-frame robot1/odom --base-frame robot1/base --min-obstacle-z 0.12 --max-obstacle-z 1.65 --depth-max-range 2.8 --lidar-max-range 12.0 --autosave-interval 20.0" + st,
          "planner": ros + t1 + f"planner --base-frame robot1/base --goal-timeout 35.0 --replan-period 1.2 --wall-side {A.wall_side}" + st + fused,
          "controller": ros + t1 + "controller " + cam.format(d="/robot1/camera/depth/image_raw") + f" --base-frame robot1/base --scan-topic /robot1/scan --max-vx {A.max_vx} --wall-side {A.wall_side}" + st + " -r /cmd_vel:=/robot1/cmd_vel_explore",
          "people": ros.replace("exec ", "exec nice -n 5 ") + f"{YPY} {H}/t1_nodes.py people --weights {YW} --imgsz {A.imgsz} --confidence 0.35 --rgb-topic /robot1/camera/image_raw " + cam.format(d="/robot1/camera/depth/image_raw") + st,
          "bridge": ros + f"python3 {H}/mission_bridge.py" + (" --slam-on" if A.slam == "on" else "") + st + fused}
if A.explorer == "scope" and "planner" in C: C["planner"] = ros + f"python3 {H}/scope_explorer.py --base-frame robot1/base" + (" --set half_fov=57" if A.side == "fov120" else "") + st + fused
if PK != "off" and "planner" in C:
    if A.explorer != "scope" or A.slam != "on": sys.exit("--percep 은 --explorer scope --slam on 에서만")
    half, tol, look = {"A": (57, 12, 1.0), "B": (107, 60, .2), "G": (107, 60, .2), "C": (180, 170, .2), "D": (57, 60, .2), "E": (57, 45, .2), "F": (57, 45, .2)}[PK[0]]          # 본 곳 칠하는 반쪽 시야, 도착한 뒤 돌 때 허용 각도, 멈춰서 보는 시간
    C["planner"] = ros + f"python3 {H}/scope_explorer.py --base-frame robot1/base --set half_fov={half},turn_tol={tol},look_time={look}" + st + fused
    if PK[0] in "BGC": C["people"] = C["people"].replace("--depth-topic /robot1/camera/depth/image_raw", "--depth-topic /robot1/unused_depth").replace("--camera-info-topic /robot1/camera/camera_info", "--camera-info-topic /robot1/unused_info")
    if PK == "F": C["aim"] = ros + f"python3 {H}/body_aim.py" + st
if A.slam != "off": C |= {"slam": ros + f"ros2 launch {H}/slam.launch.py mode:={A.slam}"}
if A.stack == "full":
    C |= {"nav": ros + f"ros2 launch {H}/nav.launch.py time_limit:={A.time_limit}", "web": f"cd {R}/ui_web; exec npx vite preview --port {WEB} --strictPort"}
P, tries = {}, {}


def start(n):
    f = open(D / f"{n}.log", "ab"); P[n] = subprocess.Popen(["bash", "-c", C[n]], stdout=f, stderr=subprocess.STDOUT, start_new_session=True); tries.setdefault(n, []).append(time.time()); print(time.strftime("%H:%M:%S"), "시작", n, P[n].pid, flush=True)


def stop(_s=None, _f=None):
    print("모두 끄는 중", flush=True); (D / "rec.ctl").unlink(missing_ok=True)
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        for p in P.values():
            try: os.killpg(p.pid, sig)
            except ProcessLookupError: pass
        t = time.time()
        while time.time() - t < wait:
            [p.poll() for p in P.values()]; alive = False
            for p in P.values():
                try: os.killpg(p.pid, 0); alive = True
                except ProcessLookupError: pass
            if not alive: break
            time.sleep(0.3)
    print("끝", flush=True); os._exit(0)


signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop); (D / "cmd.txt").write_text("\n".join(f"{k}: {v}" for k, v in C.items()) + "\n"); (D / "sim.log").unlink(missing_ok=True); start("sim")
while "[READY]" not in (D / "sim.log").read_text(errors="ignore") and P["sim"].poll() is None: time.sleep(1)
for n in C:
    if n != "sim": start(n)
(D / "up").write_text(str(time.time()))
while True:
    time.sleep(1)
    for n, p in list(P.items()):
        if p.poll() is None: continue
        recent = [t for t in tries[n] if time.time() - t < 600]; msg = f"- {time.strftime('%m-%d %H:%M:%S')} `{D.name}` 의 **{n}** 이(가) 꺼짐 (코드 {p.returncode}) → "
        if len(recent) >= 4: msg += "10분 안에 4번째라 더 띄우지 않음"; P.pop(n)
        else: msg += "다시 띄움"; start(n)
        print(msg, flush=True)
        with open(A.note, "a") as f: f.write(msg + "\n")
