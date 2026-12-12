#!/usr/bin/env bash
# 터미널 2: 관제 (세웅님 launch + 시험용 설정 사본)
source /opt/ros/jazzy/setup.bash; source ~/ares-int/install/setup.bash; export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_INT:-101}"
exec ros2 launch ~/ares_int_run/mission_real_override.launch.py config:=$HOME/ares_int_run/mission_int1.yaml \
  follower_params:=$HOME/ares-bridge-test/src/ares_planning/config/path_follower_arc.yaml \
  robots:=2 scan:=false use_sim_time:=false "$@"
