#!/usr/bin/env bash
# 팀원 RTAB-Map 설정 (test1 isaacpjt/scripts/launch_go2_rtabmap_2d.sh) 을 기록 재생으로 비교하는 래퍼. 원본은 그대로 두고 프레임 · 토픽 이름만 robot1 에 맞춘다.
# 인자 (--Reg/Strategy … --Mem/IncrementalMemory) 는 원본에서 그때그때 읽어 온다 → 원본이 바뀌면 같이 바뀐다.
# 결과는 slam_toolbox 그림자 모드와 같은 자리: /slam/map, TF 는 /slam/tf (기존 지도 · TF 에 영향 없음)
set -eo pipefail
SRC="$(cd "$(dirname "$0")/../.." && pwd)/isaacpjt/scripts/launch_go2_rtabmap_2d.sh"; DB="${1:-/tmp/rtabmap_int4.db}"
source /opt/ros/jazzy/setup.bash
mapfile -t ARGS < <(sed -n '/--delete_db_on_start/,/--ros-args/p' "$SRC" | grep -oE '^ *--[A-Za-z0-9]+/[A-Za-z0-9]+ +[^ ]+' | awk '{print $1; print $2}')
[ "${#ARGS[@]}" -ge 30 ] || { echo "원본에서 설정을 읽지 못함: $SRC" >&2; exit 1; }
echo "[RTAB-Map] 원본 설정: ${ARGS[*]}"; [ -n "$DRY" ] && exit 0
exec "$(ros2 pkg prefix rtabmap_slam)/lib/rtabmap_slam/rtabmap" --delete_db_on_start "${ARGS[@]}" --ros-args \
  -p use_sim_time:=true -p database_path:="$DB" -p frame_id:=robot1/base -p odom_frame_id:=robot1/odom -p map_frame_id:=slam_map \
  -p subscribe_rgb:=true -p subscribe_depth:=true -p subscribe_scan:=false -p approx_sync:=true -p approx_sync_max_interval:=0.20 -p sync_queue_size:=30 -p topic_queue_size:=30 \
  -r rgb/image:=/robot1/camera/image_raw -r depth/image:=/robot1/camera/depth/image_raw -r rgb/camera_info:=/robot1/camera/camera_info -r odom:=/robot1/odom \
  -r map:=/slam/map -r rtabmap:/tf:=/slam/tf
