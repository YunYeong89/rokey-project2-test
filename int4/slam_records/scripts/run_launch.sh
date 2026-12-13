# run_launch.sh <이름> <사람> <launch 인자...> : ares_bringup 으로 켠다. SPLIT=1 이면 robot_sim 과 control_center 를 tmux 두 개로
n=$1; ppl=$2; shift 2; L=~/ares_logs/int4slam/$n; mkdir -p $L; rm -f $L/up; touch $L/launch
[ -n "$(bash ~/ares_logs/int4slam/bin/left.sh)" ] && { echo "이미 도는 실행이 있음"; exit 1; }
go(){ tmux new-session -d -s $1 "cd $HOME/ares-int4 && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=77 && ros2 launch ares_bringup $2.launch.py 'people:=$ppl' log_dir:=$L $3 > $L/sup_$1.log 2>&1"; }
if [ -n "$SPLIT" ]; then go int4slamB control_center "$*"; for i in $(seq 60); do [ -f $L/up ] && break; python3 -c "import time;time.sleep(1)"; done; echo "관제 쪽 ${i}s"; python3 -c "import time;time.sleep(5)"; rm -f $L/up; go int4slam robot_sim "$*"; else go int4slam full_mission "$*"; fi
for i in $(seq 240); do [ -f $L/up ] && break; python3 -c "import time;time.sleep(1)"; done; echo "up ${i}s"
