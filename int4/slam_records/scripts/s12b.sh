W=~/ares_logs/int4slam; B=$W/bin; until grep -q ALLDONE $W/s12.out; do python3 -c "import time;time.sleep(3)"; done
w(){ python3 -c "import time;time.sleep($1)"; }; L=$W/S12_respawn; rm -rf $L; mkdir -p $L; touch $L/launch
# 인자는 기본값 그대로 (log_dir 만), ROS_LOCALHOST_ONLY 경고 확인
tmux new-session -d -s int4slam "cd ~/ares-int4 && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 && ros2 launch ares_bringup full_mission.launch.py log_dir:=$L > $L/sup.log 2>&1"
for i in $(seq 200); do [ -f $L/up ] && break; w 1; done; w 10
for k in "python3 .*/int4/robot_filter.py" "/isaac.*sim_2robots.py"; do p=$(pgrep -f "$k" | tail -1); echo "죽임: $k ($p) $(date +%T)"; kill -9 $p; w 6; done
w 60; echo "다시 켠 뒤:"; pgrep -af "robot_filter.py|sim_2robots.py" | grep -v "group.py\|bash" | cut -c1-110; grep -c READY $L/sim.log; grep "SIM\]" $L/sim.log | tail -1 | cut -c1-90
grep "RMW\|DOMAIN\|경고\|died\|finished" $L/sup.log | cut -c1-200
echo "창 강제 종료 (tmux 창을 닫음)"; tmux kill-session -t int4slam; w 22; echo "남은 프로세스:"; bash $B/left.sh; nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader; echo RESPAWNDONE
