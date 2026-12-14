# go.sh <이름> <사람> : full.sh + 센서 기록(bag, ~/ares_logs 아래에만). CAM=1 이면 카메라도 (원래 주기, zstd 압축). REC=1 이면 Isaac 뷰포트 녹화
export ROS_DOMAIN_ID=77; source /opt/ros/jazzy/setup.bash; L=~/ares_logs/int4slam/$1; rm -rf $L; mkdir -p $L; FREE=$(df --output=avail -BG ~/ares_logs | tail -1 | tr -dc 0-9)
echo "남은 디스크 ${FREE} GB | 예상 (압축 전, 10분): RGB 230 KB x 6.4 Hz + 깊이 307 KB x 11.6 Hz = 5.0 MB/s → 카메라 약 3 GB, 나머지 약 0.1 GB"
[ "$FREE" -lt 20 ] && { echo "디스크가 20 GB 보다 적어 그만둠"; exit 1; }
[ -n "$CAM" ] && T="/robot1/camera/image_raw /robot1/camera/depth/image_raw /robot1/camera/camera_info"
(for i in $(seq 240); do grep -q READY $L/sim.log 2>/dev/null && break; python3 -c "import time;time.sleep(1)"; done; [ -n "$REC" ] && echo $L/isaac.mp4 > $L/rec.ctl; exec ros2 bag record -s mcap --storage-preset-profile zstd_fast --max-cache-size 500000000 -o $L/bag $T /robot1/scan /robot1/scan_slam /robot1/odom /robot2/odom /tf /tf_static /clock > $L/bag.txt 2>&1) & RP=$!
bash ~/ares_logs/int4slam/bin/full.sh "$@" --slam ${MODE:-shadow}; kill -INT $(pgrep -f "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record .*$L/bag") 2>/dev/null; wait $RP; du -sh $L/bag
