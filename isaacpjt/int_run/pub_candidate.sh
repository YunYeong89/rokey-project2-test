#!/usr/bin/env bash
# 요구조자 후보 수동 발행: ./pub_candidate.sh [번호=1] [x=12.5] [y=7.0] [신뢰도=0.9]   (같은 번호는 임무당 한 번만 받는다)
source /opt/ros/jazzy/setup.bash; source ~/ares-int/install/setup.bash; export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-101}
ros2 topic pub -w 1 --times 3 -r 2 /victim/candidate ares_interfaces/msg/VictimCandidate \
"{id: ${1:-1}, pose: {header: {frame_id: map}, pose: {position: {x: ${2:-12.5}, y: ${3:-7.0}, z: 0.0}, orientation: {w: 1.0}}}, confidence: ${4:-0.9}, source: manual}"
