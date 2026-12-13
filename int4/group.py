#!/usr/bin/env python3
"""launch 용: 명령 하나를 따로 묶어 (프로세스 그룹) 돌리고 로그 파일에 남긴다. 끌 때 묶음 전체를 끈다.
launch 는 자기가 띄운 프로세스 하나에만 신호를 보낸다 → Isaac (python.sh 안의 파이썬) 이나 nav (launch 안의 launch) 는 속이 남을 수 있어 이것을 거친다.

    group.py <로그 파일> <기다릴 파일 또는 -> <bash 명령>      기다릴 파일에 [READY] 가 나오면 시작한다
"""
import os, signal, subprocess, sys, time
from pathlib import Path
from stack_cmds import stop_groups

log, wait, cmd = sys.argv[1:]; P = []; parent = os.getppid()


def stop(*_):
    for s in (signal.SIGINT, signal.SIGTERM): signal.signal(s, signal.SIG_IGN)
    stop_groups(P); os._exit(0)


for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP): signal.signal(s, stop)
while wait != "-" and not (Path(wait).exists() and "[READY]" in Path(wait).read_text(errors="ignore")):
    if os.getppid() != parent: stop()
    time.sleep(1)
P.append(subprocess.Popen(["bash", "-c", cmd], stdout=open(log, "ab"), stderr=subprocess.STDOUT, start_new_session=True))
while P[0].poll() is None:
    if os.getppid() != parent: stop()          # launch 가 강제로 죽었으면 남지 않고 함께 끈다
    time.sleep(0.5)
code = P[0].returncode; stop_groups(P); sys.exit(code if code >= 0 else 1)
