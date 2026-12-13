# 자세 확인: 세 자세를 가까이 놓고 뷰포트를 찍는다
B=~/ares_logs/int4slam/bin; until grep -q ALLDONE ~/ares_logs/int4slam/s5b.out; do python3 -c "import time;time.sleep(3)"; done
S=/tmp/claude-1000/s/951254805917/scratchpad/m6; export REPO=$(bash $B/snap.sh pose); cp $S/*.py $REPO/int4/
L=~/ares_logs/int4slam/S6_pose; rm -rf $L; mkdir -p $L; P="0.7,-1.3,0,stand;1.5,-0.4,0,side;2.0,0.2,0,prone"
tmux new-session -d -s int4slam "cd $REPO && export ROS_DOMAIN_ID=77 && python3 int4/run.py --log $L --note $L/r.md --stack sim --sim '--headless --lidar2 ray --view fix:-1.5,-1.6,2.0,2.2,-0.4,0.3 --people=$P' > $L/sup.log 2>&1"
for i in $(seq 150); do grep -qE "READY|Traceback" $L/sim.log 2>/dev/null && break; python3 -c "import time;time.sleep(1)"; done; python3 -c "import time;time.sleep(8)"
echo $L/shot.mp4 > $L/rec.ctl; python3 -c "import time;time.sleep(5)"; rm $L/rec.ctl; python3 -c "import time;time.sleep(4)"
grep -E "PEOPLE|Traceback|SIM\]" $L/sim.log | tail -4 | cut -c1-400; tmux send-keys -t int4slam C-c; for i in $(seq 40); do tmux has-session -t int4slam 2>/dev/null || break; python3 -c "import time;time.sleep(1)"; done
ffmpeg -v error -y -sseof -1 -i $L/shot.mp4 -frames:v 1 $L/shot.png; ls -la $L/shot.png; echo ALLDONE
