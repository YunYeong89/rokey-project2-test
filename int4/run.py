#!/usr/bin/env python3
"""int4 전체를 띄우고 지켜본다. 하나가 죽으면 다시 띄우고 NIGHT_LOG.md 에 적는다 (tmux 안에서 실행). Ctrl+C 로 모두 끈다.

    int4/run.py --log ~/ares_media/int4/logs/run1 [--stack sim|walk|explore|nav|full] [--people "x,y,yaw;..."] [--lidar2 ray] ...
환경변수: ROS_DOMAIN_ID, ISAACSIM_DIR, YOLO_PY (ultralytics 있는 python), YOLO_WEIGHTS, WEB_PORT
"""
import argparse, os, signal, subprocess, time
from pathlib import Path
from stack_cmds import build, stop_groups

H = Path(__file__).resolve().parent; R = H.parent
ap = argparse.ArgumentParser(); ap.add_argument("--log", required=True); ap.add_argument("--stack", default="full", choices=("sim", "explore", "nav", "full")); ap.add_argument("--sim", default="--headless", help="sim_2robots.py 인자")
ap.add_argument("--slam", default="off", choices=("off", "shadow", "on"), help="slam_toolbox: shadow = 옆에서 지도만 만들고 비교 (기존 지도 · TF 에 영향 없음), on = SLAM 지도와 위치로 실제 주행 (/map, map → robot1/odom)"); ap.add_argument("--yolo", default="base", choices=("base", "finetuned"), help="사람 찾기 가중치: base = yolo11n.pt, finetuned = test1 이 미세조정한 isaacpjt/models/go2_person_yolo11n.pt (받는 법은 RUN_INT4.md)"); ap.add_argument("--imgsz", default="416", help="YOLO 입력 크기"); ap.add_argument("--only", default="", help="이 이름들만 띄운다 (PC 를 나눌 때). 예: sim,filter,people  이름: sim filter mapper planner controller people bridge slam nav web. 나머지 인자는 모든 PC 에 똑같이 준다"); ap.add_argument("--turn", default="spin", choices=("spin", "arc"), help="정찰로봇이 크게 돌 때: spin = 제자리 (원래), arc = 걸으면서"); ap.add_argument("--side", default="off", choices=("off", "turn", "head", "fov120"), help="옆에 있는 사람을 지나치지 않게 (E25): turn = 옆에 안 본 곳이 넓으면 멈춰서 몸을 돌려 봄, head = 돌아가는 머리 카메라, fov120 = 앞 카메라 시야각 120도. 기본 off"); ap.add_argument("--wall-mode", default="both", choices=("both", "one_side"), help="탐색할 때 따라가는 벽: both = 양쪽 (지금 그대로), one_side = --wall-side 쪽만 (E26)"); ap.add_argument("--seed", default="", help="씨앗: 사람 자리 · 자세와 두 로봇 출발 자리를 무작위로 (같은 씨앗 = 같은 배치, scenario.py)"); ap.add_argument("--max-vx", default="1.0"); ap.add_argument("--wall-side", default="left"); ap.add_argument("--time-limit", default="600.0"); ap.add_argument("--note", default=str(R / "NIGHT_LOG.md")); A = ap.parse_args()
D = Path(A.log).expanduser(); D.mkdir(parents=True, exist_ok=True)
C = build(D, stack=A.stack, sim=A.sim, slam=A.slam, yolo=A.yolo, imgsz=A.imgsz, only=A.only, max_vx=A.max_vx, wall_side=A.wall_side, time_limit=A.time_limit, side=A.side, wall_mode=A.wall_mode, seed=A.seed, turn=A.turn)          # 노드별 명령은 stack_cmds.py 에 (launch 와 함께 쓴다)
P, tries = {}, {}


def start(n):
    f = open(D / f"{n}.log", "ab"); P[n] = subprocess.Popen(["bash", "-c", C[n]], stdout=f, stderr=subprocess.STDOUT, start_new_session=True); tries.setdefault(n, []).append(time.time()); print(time.strftime("%H:%M:%S"), "시작", n, P[n].pid, flush=True)


def stop(_s=None, _f=None):
    print("모두 끄는 중", flush=True); (D / "rec.ctl").unlink(missing_ok=True)
    stop_groups(P.values())
    print("끝", flush=True); os._exit(0)


signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop); (D / ("cmd_" + "_".join(C) + ".txt" if A.only else "cmd.txt")).write_text("\n".join(f"{k}: {v}" for k, v in C.items()) + "\n")
if "sim" in C: (D / "sim.log").unlink(missing_ok=True); start("sim")          # 없으면 (--only) 다른 PC 의 시뮬레이터를 쓴다: 노드들은 /clock 이 올 때까지 스스로 기다린다
while "sim" in C and "[READY]" not in (D / "sim.log").read_text(errors="ignore") and P["sim"].poll() is None: time.sleep(1)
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
