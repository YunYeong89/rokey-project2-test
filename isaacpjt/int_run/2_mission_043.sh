#!/usr/bin/env bash
# 터미널 2 (min_vx 0.43 시험): 1_bridge_043.sh 와 꼭 짝으로
source /opt/ros/jazzy/setup.bash; source ~/ares-int/install/setup.bash; export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_INT:-101}"
exec ros2 launch ~/ares_int_run/mission_real_override.launch.py config:=$HOME/ares_int_run/mission_int1.yaml \
  follower_params:=$HOME/ares_int_run/path_follower_arc_043.yaml \
  robots:=2 scan:=false use_sim_time:=false "$@"
