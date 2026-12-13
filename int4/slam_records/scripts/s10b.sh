B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; until grep -q ALLDONE $W/s9c.out; do python3 -c "import time;time.sleep(3)"; done
source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=77 REPO=$W/snap_s10 SIMX=--state-topics
rm -rf $W/S10_state_bag
( until [ -s $W/S10_state/sup.log ] || grep -q READY $W/S10_state/sim.log 2>/dev/null; do python3 -c "import time;time.sleep(1)"; done; exec timeout -s INT 900 ros2 bag record -o $W/S10_state_bag /robot1/joint_states /robot1/imu /robot1/ground_truth /robot1/odom /robot1/cmd_vel /robot1/scan /clock /tf /tf_static ) > $W/s10bag.out 2>&1 &
NOFILM=1 bash $B/one.sh S10_state "0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90" --slam shadow
pkill -INT -f "S10_state_ba[g]"; python3 -c "import time;time.sleep(5)"; echo ALLDONE
