#!/bin/bash
# mission.sh <이름> <정책> <사람들> <로봇 출발> [최대 초, 기본 1500] : --stack full 임무 1번 (창 없이, 도메인 102). 기록 ~/ares_logs/policy/<이름>
R=$(cd "$(dirname "$0")/../../../.." && pwd); n=$1; L=~/ares_logs/policy/$n; export ROS_DOMAIN_ID=102 NOFILM=1 ARES_REC_FPS=8; Z() { python3 -c "import time;time.sleep($1)"; }
[ "$(df --output=avail -BG ~ | tail -1 | tr -dc 0-9)" -lt 20 ] && { echo "디스크 부족"; exit 1; }
pgrep -af "isaacsim/kit/python|int4/run.py|sim_2robots.py" | grep -v "bash\|pgrep" && { echo "다른 시뮬이 돌고 있음"; exit 1; }
mkdir -p "$L"; echo "$3" > "$L/people.txt"; echo "$2" > "$L/policy.txt"; git -C "$R" rev-parse HEAD > "$L/commit.txt"
tmux new-session -d -s policy_run "export ROS_DOMAIN_ID=102 ARES_REC_FPS=8; cd $R; exec python3 int4/run.py --log $L --note $L/restarts.md --stack full --sim '--headless --lidar2 ray --policy $2 --spawns=$4 --people=$3' > $L/run.out 2>&1"
for i in $(seq 240); do [ -f "$L/up" ] && break; Z 1; done; [ -f "$L/up" ] || { echo "켜지 못함"; tmux send-keys -t =policy_run: C-c; exit 1; }
source /opt/ros/jazzy/setup.bash; source "$R/install/setup.bash"; python3 "$R/int4/tools/perf_log.py" --out "$L/perf.csv" > "$L/perf.txt" 2>&1 & P=$!
echo "$L/isaac.mp4" > "$L/rec.ctl"; Z 20; echo "$n 처음 RTF $(grep -o "RTF=[0-9.]*" "$L/sim.log" | tail -2 | tr '\n' ' ')"
node "$R/int4/tools/web_driver.mjs" "$L" http://localhost:5175 "${5:-1500}" 1 > "$L/web.out" 2>&1
grep -q "임무 시작" "$L/nav.log" || echo "$n 출동이 접수되지 않음"; grep -q "임무 종료" "$L/nav.log" || echo "$n 임무를 끝내지 못함"
rm -f "$L/rec.ctl"; Z 4; kill -INT $P; wait $P; tmux send-keys -t =policy_run: C-c; for i in $(seq 60); do tmux has-session -t =policy_run 2>/dev/null || break; Z 1; done; echo DONE > "$L/done"; echo "$n 끝 $(date +%T) $(tail -1 "$L/perf.txt")"
