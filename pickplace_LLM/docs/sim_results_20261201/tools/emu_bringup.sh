#!/bin/bash
# 두산 에뮬레이터(virtual) bringup — 이 컴퓨터 안에서만 (도메인 199, LOCALHOST). 실제 로봇 IP 를 쓰지 않음.
source /opt/ros/jazzy/setup.bash
source ~/cobot1_ws/ws_cobot_pjt/ws_dsr/install/setup.bash
export ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual host:=127.0.0.1 "$@"
