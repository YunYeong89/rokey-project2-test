"""노드별 실행 명령. run.py (실험용) 와 ares_bringup 의 launch 파일이 함께 읽는다. 명령과 인자는 여기에만 적는다.

    C = build(Path("로그 폴더"), slam="on", sim="--headless --lidar2 ray")   # {이름: bash 명령}
환경변수: ROS_DOMAIN_ID, ISAACSIM_DIR, YOLO_PY (ultralytics 있는 python), YOLO_WEIGHTS, WEB_PORT
"""
import os, shlex, signal, time
from pathlib import Path

H = Path(__file__).resolve().parent; R = H.parent
ROBOT_PC = ("sim", "filter", "mapper", "controller", "people", "head"); CONTROL_PC = ("planner", "bridge", "nav", "slam", "web")          # PC 두 대로 나눌 때 (MULTI_PC.md): 카메라를 쓰는 노드는 모두 시뮬 PC 에


def build(D, stack="full", sim="--headless", slam="off", yolo="base", imgsz="416", only="", max_vx="1.0", wall_side="left", time_limit="600.0", side="off", wall_mode="both", seed="", turn="spin"):
    E = os.environ; DOM = E.get("ROS_DOMAIN_ID", "77"); ISAAC = E.get("ISAACSIM_DIR", str(Path.home() / "isaacsim"))
    if str(seed):          # 무작위 배치 (scenario.py). 시뮬 인자에 사람 · 출발 자리를 직접 적었으면 그것이 먼저다
        from scenario import scenario
        p, r = scenario(seed); sim += (f" --people='{p}'" if "--people" not in sim else "") + (f" --spawns='{r}'" if "--spawns" not in sim else "")
    if "--lidar1" not in sim: sim += " --lidar1 ray"          # robot1 라이다 기본값 (E13). 원래 RTX 라이다로 돌리려면 --sim "--lidar1 rtx ..."
    if side == "fov120": sim += " --cam-fov 120"          # 옆 사람 지나침 줄이기 (E25): off = 지금 그대로, turn = 멈춰서 몸을 돌려 봄, head = 머리 카메라, fov120 = 앞 카메라를 넓게
    if side == "head": sim += " --head-cam --head-every 16 --head-renders 1"
    YPY = E.get("YOLO_PY", str(Path.home() / "yolo_venv/bin/python")); YW = E.get("YOLO_WEIGHTS", str(R / ("isaacpjt/models/go2_person_yolo11n.pt" if yolo == "finetuned" else "yolo11n.pt"))); WEB = E.get("WEB_PORT", "5175")
    fused = " -r /map:=/map_fused" if slam == "on" else ""          # on: 탐색기 · 어댑터 (→ Nav2, 웹) 는 SLAM 지도 + 깊이 장애물을 합친 지도를 쓴다
    ros = f"source /opt/ros/jazzy/setup.bash; source {R}/install/setup.bash; export ROS_DOMAIN_ID={DOM} INT4_OUT={D} OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2; exec "
    isaac = (f"unset AMENT_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH; export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH={ISAAC}/exts/isaacsim.ros2.bridge/jazzy/lib "
             f"ROS_DOMAIN_ID={DOM} ARES_REC_CTL={D}/rec.ctl; exec {ISAAC}/python.sh ")
    st = " --ros-args -p use_sim_time:=true"; t1 = f"python3 {H}/t1_nodes.py "; cam = "--depth-topic {d} --camera-info-topic /robot1/camera/camera_info"
    C = {"sim": isaac + f"{H}/sim_2robots.py --trace {D}/trace.csv {shlex.join(shlex.split(sim))}" + (" --slam-scan" if slam != "off" else "")}
    if stack in ("explore", "full"):
        C |= {"filter": ros + f"python3 {H}/robot_filter.py" + (" --flat" + " robot1" * ("--lidar1 ray" in sim) + " robot2" * ("--lidar2 ray" in sim) if "ray" in sim else "") + (" --slam" if slam != "off" else "") + st,
              "mapper": ros + t1 + "mapper " + ("--slam-on " if slam == "on" else "") + cam.format(d="/robot1/depth_map") + " --scan-topic /robot1/scan_map --odom-frame robot1/odom --base-frame robot1/base --min-obstacle-z 0.12 --max-obstacle-z 1.65 --depth-max-range 2.8 --lidar-max-range 12.0 --autosave-interval 20.0" + st,
              "planner": ros + t1 + f"planner --base-frame robot1/base --goal-timeout 35.0 --replan-period 1.2 --wall-side {wall_side}" + (" --look-side" if side == "turn" else " --cam-half 57" if side == "fov120" else "") + (" --one-side" if wall_mode == "one_side" else "") + st + fused,
              "controller": ros + t1 + "controller " + cam.format(d="/robot1/camera/depth/image_raw") + f" --base-frame robot1/base --scan-topic /robot1/scan --max-vx {max_vx} --wall-side {wall_side}" + (" --arc-turn" if turn == "arc" else "") + st + " -r /cmd_vel:=/robot1/cmd_vel_explore",
              "people": ros.replace("exec ", "exec nice -n 5 ") + f"{YPY} {H}/t1_nodes.py people --weights {YW} --imgsz {imgsz} --confidence 0.35 --rgb-topic /robot1/camera/image_raw " + cam.format(d="/robot1/camera/depth/image_raw") + st,
              "bridge": ros + f"python3 {H}/mission_bridge.py" + (" --slam-on" if slam == "on" else "") + st + fused}
    if side == "head" and stack in ("explore", "full"): C["head"] = ros.replace("exec ", "exec nice -n 5 ") + f"{YPY} {H}/head_people.py --weights {YW} --imgsz {imgsz}" + st + fused
    if slam != "off": C |= {"slam": ros + f"ros2 launch {H}/slam.launch.py mode:={slam}"}
    if stack == "full":
        C |= {"nav": ros + f"ros2 launch {H}/nav.launch.py time_limit:={time_limit}", "web": f"cd {R}/ui_web; exec npx vite preview --port {WEB} --strictPort"}
    if only:
        want = [n.strip() for n in only.split(",") if n.strip()]; bad = [n for n in want if n not in C]
        if bad: raise SystemExit(f"--only 에 모르는 이름: {bad}. 지금 설정에서 쓸 수 있는 이름: {list(C)}")
        C = {n: C[n] for n in C if n in want}
    return C


def stop_groups(ps):
    """프로세스 묶음 (start_new_session) 을 SIGINT → SIGTERM → SIGKILL 순으로 모두 끈다"""
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        for p in ps:
            try: os.killpg(p.pid, sig)
            except ProcessLookupError: pass
        t = time.time()
        while time.time() - t < wait:
            [p.poll() for p in ps]; alive = False
            for p in ps:
                try: os.killpg(p.pid, 0); alive = True
                except ProcessLookupError: pass
            if not alive: break
            time.sleep(0.3)
