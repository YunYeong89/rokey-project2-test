#!/usr/bin/env python3
"""Run the two-robot test stack. Nav2 replaces int4's custom A*/DWA motion.

Existing CLI/environment variables are retained. --print-commands is read-only.
A navigation-process crash stops the whole stack: blindly restarting an action
client can leave its previously accepted motion goal orphaned in Nav2.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

CRITICAL = {"sim", "filter", "mapper", "planner", "controller", "inputs", "bridge", "nav"}


def argument_parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--log", required=True)
    p.add_argument("--stack", default="full", choices=("sim", "explore", "nav", "full"))
    p.add_argument("--sim", default="--headless", help="sim_2robots.py arguments")
    p.add_argument("--slam", default="off", choices=("off", "shadow"))
    p.add_argument("--max-vx", type=float, default=1.0)
    p.add_argument("--wall-side", choices=("left", "right"), default="left")
    p.add_argument("--time-limit", type=float, default=0.0, help="임무 제한 시간 [s]. 0 = 제한 없음")
    p.add_argument("--explorer", default="legacy", choices=("legacy", "scope"), help="갈 곳을 고르는 방식. 길 찾기와 걷기는 둘 다 Nav2")
    p.add_argument("--area", default="part", choices=("part", "full"), help="part = 로비 둘레, full = 병원 전체 (약 76 x 42 m)")
    p.add_argument("--yolo", default="recall", choices=("recall", "base"), help="recall = 다시 학습한 가중치 (test1), base = yolo11n")
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--note", default=None)
    p.add_argument("--print-commands", action="store_true")
    return p


def yolo_weights(kind, root):
    """다시 학습한 가중치는 저장소에 또 넣지 않고 origin/test1 에서 꺼내 ~/ares_models 에 둔다"""
    if kind == "base":
        return root/"yolo11n.pt"
    f = Path.home()/"ares_models/go2_person_yolo11n_recall.pt"
    if not f.exists():
        b = subprocess.run(["git", "-C", str(root), "show", "origin/test1:isaacpjt/models/"+f.name], capture_output=True)
        if b.returncode:
            raise SystemExit(f"{f} 가 없고 origin/test1 에서도 꺼내지 못함 (또는 --yolo base): {b.stderr.decode()[:200]}")
        f.parent.mkdir(exist_ok=True)
        f.write_bytes(b.stdout)
    return f


def build_commands(args, root: Path, env=None):
    env = os.environ if env is None else env
    home, logs = root/"int4", Path(args.log).expanduser().resolve()
    q = lambda value: shlex.quote(str(value))
    join = lambda *values: shlex.join([str(value) for value in values])
    domain = env.get("ROS_DOMAIN_ID", "102")
    isaac = env.get("ISAACSIM_DIR", str(Path.home()/"isaacsim"))
    yolo = env.get("YOLO_PY", str(Path.home()/"yolo_venv/bin/python"))
    weights = env.get("YOLO_WEIGHTS") or str(yolo_weights(args.yolo, root))
    web = env.get("WEB_PORT", "5175")
    ros = (f"source /opt/ros/jazzy/setup.bash && source {q(root/'install/setup.bash')} && "
           f"export ROS_DOMAIN_ID={q(domain)} INT4_OUT={q(logs)} "
           "OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2"
           # 탐색 범위, 지도 범위 (x최소,x최대,y최소,y최대)
           f"{' INT4_BOUNDS=-48.2,26.8,-4.2,36.8 INT4_MAP=-52,30,-8,40' if args.area == 'full' else ''} && exec ")
    sim_env = ("unset AMENT_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH; "
               "export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp "
               f"LD_LIBRARY_PATH={q(Path(isaac)/'exts/isaacsim.ros2.bridge/jazzy/lib')} "
               f"ROS_DOMAIN_ID={q(domain)} ARES_REC_CTL={q(logs/'rec.ctl')}; exec ")
    sim_args = shlex.split(args.sim)
    if args.area == "full":          # RTX 라이다는 되돌아오지 않은 빛을 빈칸으로 봐서 벽 너머까지 빈 땅으로 찍는다
        sim_args += ["--area", "full"]
        for option in ("--lidar1", "--lidar2"):
            if not any(v.split("=")[0] == option for v in sim_args):
                sim_args += [option, "ray"]
    commands = {"sim": sim_env + join(Path(isaac)/"python.sh", home/"sim_2robots.py",
                    "--trace", logs/"trace.csv", *sim_args, *(["--slam-scan"] if args.slam != "off" else []))}
    sim_time = ["--ros-args", "-p", "use_sim_time:=true"]
    configured = sim_time + ["--params-file", str(home/"config/nav2_migration.yaml")]
    def py(script, *argv, configured_node=False):
        return ros + join("python3", home/script, *argv, *(configured if configured_node else sim_time))
    if args.stack != "sim":
        flat = []
        for robot in ("robot1", "robot2"):
            option = "--lidar"+robot[-1]
            is_ray = option+"=ray" in sim_args or any(
                sim_args[i] == option and sim_args[i+1] == "ray" for i in range(len(sim_args)-1))
            if is_ray:
                flat.append(robot)
        commands["filter"] = py("robot_filter.py", *(["--flat", *flat] if flat else []),
                                *(["--slam"] if args.slam != "off" else []))
        commands["mapper"] = py("t1_nodes.py", "mapper", "--depth-topic", "/robot1/depth_map",
                "--camera-info-topic", "/robot1/camera/camera_info", "--scan-topic", "/robot1/scan_map",
                "--odom-frame", "robot1/odom", "--base-frame", "robot1/base", "--min-obstacle-z", "0.12",
                "--max-obstacle-z", "1.65", "--depth-max-range", "2.8", "--lidar-max-range", "12.0",
                "--autosave-interval", "20.0")
        commands["inputs"] = py("nav2_inputs.py", configured_node=True)
        commands["nav"] = ros + join("ros2", "launch", home/"nav.launch.py",
                f"mission:={'true' if args.stack == 'full' else 'false'}",
                f"rosbridge:={'true' if args.stack == 'full' else 'false'}",
                f"time_limit:={args.time_limit}", f"max_vx:={args.max_vx}")
        commands["planner"] = py("t1_nodes.py", "planner", "--base-frame", "robot1/base",
                "--goal-timeout", "35.0", "--replan-period", "1.2", "--wall-side", args.wall_side,
                configured_node=True)
        if args.explorer == "scope":
            commands["planner"] = py("scope_explorer.py", "--base-frame", "robot1/base", configured_node=True)
        commands["controller"] = py("nav2_path_follower.py", configured_node=True)
        if args.explorer == "scope":
            commands["controller"] += " -p scan_repeat:=true"
        commands["people"] = ros + join("nice", "-n", "5", yolo, home/"t1_nodes.py", "people",
                "--weights", weights, "--imgsz", args.imgsz, "--confidence", "0.35", "--rgb-topic", "/robot1/camera/image_raw",
                "--depth-topic", "/robot1/camera/depth/image_raw", "--camera-info-topic",
                "/robot1/camera/camera_info", *sim_time)
        commands["bridge"] = py("mission_bridge.py", configured_node=True)
    if args.slam != "off":
        commands["slam"] = ros + join("ros2", "launch", home/"slam.launch.py", f"mode:={args.slam}")
    if args.stack == "full":
        commands["web"] = f"cd {q(root/'ui_web')} && exec " + join("npx", "vite", "preview", "--port", web, "--strictPort")
    return commands


def stop_processes(processes):
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        for process in processes.values():
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic()+wait
        while time.monotonic() < deadline:
            alive = False
            for process in processes.values():
                process.poll()
                try:
                    os.killpg(process.pid, 0)
                    alive = True
                except ProcessLookupError:
                    pass
            if not alive:
                return
            time.sleep(0.1)


def main(argv=None):
    args = argument_parser().parse_args(argv)
    if not 0 < args.max_vx <= 1.5:
        raise SystemExit("--max-vx must be in (0, 1.5] m/s")
    root = Path(__file__).resolve().parent.parent
    commands = build_commands(args, root)
    if args.print_commands:
        print("\n".join(f"{name}: {cmd}" for name, cmd in commands.items()))
        return 0
    logs = Path(args.log).expanduser().resolve()
    logs.mkdir(parents=True, exist_ok=True)
    note = Path(args.note).expanduser() if args.note else root/"NIGHT_LOG.md"
    processes, starts = {}, {}
    stopping = False
    def signal_stop(_signum, _frame):
        nonlocal stopping
        stopping = True
    def start(name):
        with open(logs/f"{name}.log", "ab") as stream:
            processes[name] = subprocess.Popen(["bash", "-c", commands[name]], stdout=stream,
                    stderr=subprocess.STDOUT, start_new_session=True)
        starts.setdefault(name, []).append(time.monotonic())
        print(time.strftime("%H:%M:%S"), "시작", name, processes[name].pid, flush=True)
    signal.signal(signal.SIGINT, signal_stop)
    signal.signal(signal.SIGTERM, signal_stop)
    (logs/"cmd.txt").write_text("\n".join(f"{k}: {v}" for k, v in commands.items())+"\n")
    (logs/"up").unlink(missing_ok=True)
    (logs/"sim.log").unlink(missing_ok=True)
    try:
        start("sim")
        while not stopping:
            if processes["sim"].poll() is not None:
                raise RuntimeError("simulator exited before READY")
            if "[READY]" in (logs/"sim.log").read_text(errors="ignore"):
                break
            time.sleep(1)
        if stopping:
            return 0
        for name in commands:
            if name != "sim":
                start(name)
        (logs/"up").write_text(str(time.time()))  # spawned, not Nav2 lifecycle-ready
        while not stopping:
            time.sleep(0.5)
            for name, process in list(processes.items()):
                if process.poll() is None:
                    continue
                message = f"- {time.strftime('%m-%d %H:%M:%S')} {logs.name}: {name} exited ({process.returncode})"
                if name in CRITICAL:
                    with note.open("a") as stream:
                        stream.write(message+"; stop entire stack (Nav2 ownership safety)\n")
                    raise RuntimeError(message)
                recent = [t for t in starts[name] if time.monotonic()-t < 600]
                if len(recent) >= 4:
                    processes.pop(name)
                    message += "; retry limit reached"
                else:
                    start(name)
                    message += "; restarted"
                with note.open("a") as stream:
                    stream.write(message+"\n")
                print(message, flush=True)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
        return 1
    finally:
        (logs/"up").unlink(missing_ok=True)
        (logs/"rec.ctl").unlink(missing_ok=True)
        stop_processes(processes)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
