# run_seed.sh 와 같고 보급로봇 빼내기를 켤 수 있다 (ESC=1). 사람 자리는 씨앗, 로봇 출발 자리는 SPAWN
n=$1; shift 2; L=~/ares_logs/int4slam/$n; mkdir -p $L; rm -f $L/up; touch $L/launch
[ -n "$(bash ~/ares_logs/int4slam/bin/left.sh)" ] && { echo "이미 도는 실행이 있음"; exit 1; }
X=""; [ -n "$SPAWN" ] && X="'sim_extra:=--spawns=$SPAWN'"
tmux new-session -d -s int4slam "cd $HOME/ares-int4 && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=77 ARES_ROOT=$REPO INT4_DEPTH_LOG=1 INT4_NAV_GUARD=1 INT4_SUPPLY_ESCAPE=${ESC:-0} && ros2 launch ares_bringup full_mission.launch.py log_dir:=$L $X $* > $L/sup_int4slam.log 2>&1"
for i in $(seq 240); do [ -f $L/up ] && break; python3 -c "import time;time.sleep(1)"; done; echo "up ${i}s"; [ -f $L/up ]
