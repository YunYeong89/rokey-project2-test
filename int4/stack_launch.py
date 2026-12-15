"""ares_bringup 의 launch 파일 셋이 함께 쓰는 본체. 명령은 stack_cmds.py 에서 읽는다 (여기에는 적지 않는다)."""
import os, shlex, sys, time
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument as Arg, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import stack_cmds as S


def env_info():
    e = os.environ; d = e.get("ROS_DOMAIN_ID"); out = [f"ROS_DOMAIN_ID = {d or '77 (정해져 있지 않아 노드에는 77 을 쓴다)'}", f"RMW_IMPLEMENTATION = {e.get('RMW_IMPLEMENTATION') or '정해져 있지 않음 (ROS 기본값. Isaac 은 rmw_fastrtps_cpp)'}"]
    if e.get("ROS_LOCALHOST_ONLY", "0") not in ("", "0"): out.append("[경고] ROS_LOCALHOST_ONLY 가 켜져 있다. 다른 PC 와 통신하지 못한다 (unset ROS_LOCALHOST_ONLY)")
    if e.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "").upper() in ("LOCALHOST", "OFF"): out.append("[경고] ROS_AUTOMATIC_DISCOVERY_RANGE 때문에 다른 PC 를 찾지 못한다")
    if e.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") != "rmw_fastrtps_cpp": out.append("[경고] Isaac 은 rmw_fastrtps_cpp 로 돈다. 노드와 다르면 통신이 안 될 수 있다")
    return [LogInfo(msg=m) for m in out]


def setup(ctx, names):
    a = lambda k: LaunchConfiguration(k).perform(ctx)  # noqa: E731
    D = Path(a("log_dir")).expanduser(); D.mkdir(parents=True, exist_ok=True); sim = f"--lidar1 {a('lidar1')} --lidar2 {a('lidar2')}" + (" --headless" if a("headless") == "true" else "") + (f" --people={shlex.quote(a('people'))}" if a("people") and not a("seed") else "")
    if a("sim_extra"): sim += " " + a("sim_extra")
    C = S.build(D, stack="full", sim=sim, slam=a("slam"), yolo=a("yolo"), imgsz=a("imgsz") or ("640" if a("yolo") == "finetuned" else "416"), time_limit=str(float(a("time_limit"))), side=a("side"), wall_mode=a("wall_mode"), seed=a("seed"), turn=a("turn"), max_vx=a("max_vx")); C = {n: c for n, c in C.items() if names is None or n in names}
    (D / f"cmd{'' if names is None else '_' + '_'.join(C)}.txt").write_text("\n".join(f"{k}: {v}" for k, v in C.items()) + "\n"); here = "sim" in C
    if here: (D / "sim.log").unlink(missing_ok=True)
    (D / "up").unlink(missing_ok=True); run = [sys.executable, str(S.H / "group.py")]; wait = str(D / "sim.log") if here else "-"
    # 시뮬 준비가 끝난 뒤 나머지를 켠다 (시뮬이 다른 PC 에 있으면 노드들이 /clock 을 스스로 기다린다). 죽으면 2초 뒤 다시 켠다
    P = [ExecuteProcess(name=n, cmd=[*run, str(D / f"{n}.log"), "-" if n == "sim" else wait, c], respawn=True, respawn_delay=2.0, output="screen", sigterm_timeout="22", sigkill_timeout="6") for n, c in C.items()]
    return [LogInfo(msg=f"로그 {D}"), LogInfo(msg=f"띄우는 것: {', '.join(C)}"), *P, ExecuteProcess(name="up", cmd=[*run, str(D / "up.log"), wait, f"date +%s > {shlex.quote(str(D / 'up'))}"], output="screen")]


def description(names=None):
    A = [Arg("slam", default_value="on", choices=["off", "shadow", "on"], description="on = SLAM 지도와 위치로 주행"), Arg("people", default_value="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90", description="사람 자리 x,y,방향[,stand|side|prone] 을 ; 로 잇는다"),
         Arg("turn", default_value="spin", choices=["spin", "arc"], description="정찰로봇이 크게 돌 때: spin = 제자리, arc = 걸으면서"), Arg("max_vx", default_value="1.0", description="정찰로봇 탐색 최고 속도 [m/s]"),
         Arg("yolo", default_value="base", choices=["base", "finetuned"]), Arg("imgsz", default_value="", description="YOLO 입력 크기 (비우면 base 416, finetuned 640)"), Arg("side", default_value="off", choices=["off", "turn", "head", "fov120"], description="옆 사람 지나침 줄이기 (E25)"), Arg("wall_mode", default_value="both", choices=["both", "one_side"], description="따라가는 벽 (E26)"), Arg("seed", default_value="", description="씨앗: 사람과 로봇 출발 자리를 무작위로 (people 은 무시)"), Arg("headless", default_value="true", choices=["true", "false"]),
         Arg("lidar1", default_value="ray", choices=["ray", "rtx"]), Arg("lidar2", default_value="ray", choices=["ray", "rtx"]), Arg("time_limit", default_value="600.0", description="임무 제한 시간 [s]"),
         Arg("log_dir", default_value=f"~/ares_logs/int4/launch_{time.strftime('%m%d_%H%M%S')}"), Arg("sim_extra", default_value="", description="sim_2robots.py 에 더 줄 인자")]
    return LaunchDescription([*A, *env_info(), OpaqueFunction(function=lambda ctx: setup(ctx, names))])
