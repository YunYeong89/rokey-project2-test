S=/tmp/claude-1000/s/399875223235/scratchpad; export ARES_ROS_DOMAIN_ID=77 ROS_DOMAIN_ID_INT=77 ROS_DOMAIN_ID=77
export GAIT_DIR=~/ares_logs/int1_dry043_gait BRIDGE_LOG=~/ares_logs/int1_dry043_bridge.log
cd ~/ares_int_run; set -m
./1_bridge_043.sh --headless > $S/d43_b.txt 2>&1 & B=$!
for i in $(seq 120); do grep -qE "rtf=|Traceback|Error:" $S/d43_b.txt && break; sleep 1; done; echo "브리지 준비 ${i}s"
./2_mission_043.sh rosbridge:=false > $S/d43_m.txt 2>&1 & MI=$!
source /opt/ros/jazzy/setup.bash; source ~/ares-int/install/setup.bash
python3 monitor.py --out ~/ares_logs/int1_dry043_monitor.jsonl --max-wait 330 > $S/d43_mon.txt 2>&1 & MO=$!
sleep 10; for r in robot1 robot2; do ros2 param get /$r/path_follower min_vx; ros2 param get /$r/path_follower rotate_in_place_deg; ros2 param get /$r/path_follower max_wz; done
ros2 service call /start_mission std_srvs/srv/Trigger | tail -1
sleep 8; ./pub_candidate.sh > /dev/null
ros2 service call /confirm_victim ares_interfaces/srv/ConfirmVictim "{id: 1, decision: 0}" | tail -1
wait $MO; kill -INT -- -$MI; kill -INT -- -$B; sleep 12; jobs -l; kill -- -$B -$MI 2>/dev/null
python3 report.py --monitor ~/ares_logs/int1_dry043_monitor.jsonl --bridge ~/ares_logs/int1_dry043_bridge.log --gait ~/ares_logs/int1_dry043_gait
echo "== 시작 로그"; grep -E "Match\]|다듬기|policy|정책|clear|debris|잔해|ROS\]|Traceback|rror" $S/d43_b.txt | cut -c1-220 | head -40
