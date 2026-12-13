# ppltest.sh <이름> <사람> [시뮬 추가 인자] : 로봇은 서 있고, 사람이 두 라이다에 보이는지
B=~/ares_logs/int4slam/bin; L=~/ares_logs/int4slam/$1; rm -rf $L; mkdir -p $L; cd ~/ares-int4; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=77
tmux new-session -d -s int4slam "cd ~/ares-int4 && export ROS_DOMAIN_ID=77 && python3 int4/run.py --log $L --note $L/r.md --stack sim --slam shadow --sim '--headless --lidar2 ray --view robot1 --people=$2 $3' > $L/sup.log 2>&1"
for i in $(seq 150); do grep -qE "READY|Traceback" $L/sim.log 2>/dev/null && break; python3 -c "import time;time.sleep(1)"; done; python3 -c "import time;time.sleep(5)"
python3 $B/seeppl.py $1 8 "$2"; [ -n "$SHOT" ] && { echo $L/shot.mp4 > $L/rec.ctl; python3 -c "import time;time.sleep(4)"; rm $L/rec.ctl; python3 -c "import time;time.sleep(3)"; }
grep -E "PEOPLE|Traceback|SIM\]" $L/sim.log | tail -4 | cut -c1-200; tmux send-keys -t int4slam C-c; for i in $(seq 40); do tmux has-session -t int4slam 2>/dev/null || break; python3 -c "import time;time.sleep(1)"; done
