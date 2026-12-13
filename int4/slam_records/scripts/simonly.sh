# simonly.sh <이름> <run.py --sim 인자>
L=~/ares_logs/int4slam/slice_$1; mkdir -p $L; rm -f $L/*; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=77; cd ~/ares-int4
tmux new-session -d -s int4slam "cd ~/ares-int4 && export ROS_DOMAIN_ID=77 && python3 int4/run.py --log $L --stack sim --sim '$2' > $L/sup.log 2>&1"
for i in $(seq 120); do grep -q READY $L/sim.log 2>/dev/null && break; python3 -c "import time;time.sleep(1)"; done; python3 -c "import time;time.sleep(6)"
python3 ~/ares_logs/int4slam/bin/slice.py $1 25; grep "\[SIM\]" $L/sim.log | tail -1; tmux send-keys -t int4slam C-c; for i in $(seq 40); do tmux has-session -t int4slam 2>/dev/null || break; python3 -c "import time;time.sleep(1)"; done; tmux has-session -t int4slam 2>/dev/null && echo "아직 안 꺼짐"; true
