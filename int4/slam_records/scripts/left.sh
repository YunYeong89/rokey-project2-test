# 남은 시나리오 프로세스 수와 이름 (도구 · 이 스크립트는 뺀다)
ps -eo pid,args | grep -E "ares-int4/int4/|isaacsim/|nav2_|slam_toolbox|mission_fsm|robot_task_server|rosbridge|vite preview|ros2 launch|static_transform" | grep -vE "grep|/tools/|shell-snapshots|int4slam/bin|tmux" | cut -c1-150
