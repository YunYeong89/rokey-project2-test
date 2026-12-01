#!/bin/bash
# 시뮬레이션 프로세스만 정리 (에뮬레이터 컨테이너 · bringup · 서버 · RViz)
me=$$
for pat in emu_server ros2_control_node robot_state_publisher gripper_virtual_node "launch m0609_rg2_bringup" "rviz2 -d" joint_state_publisher spawner; do
  for p in $(pgrep -f -- "$pat"); do [ "$p" != "$me" ] && kill "$p" 2>/dev/null; done
done
docker rm -f dsr01_emulator >/dev/null 2>&1
sleep 2
docker ps --format '{{.Names}}'
