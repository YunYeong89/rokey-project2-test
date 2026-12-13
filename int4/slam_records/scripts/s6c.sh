# 카메라를 녹화하는 주행 2번 (배치 A, B). 나중에 같은 프레임을 두 가중치에 넣는다
B=~/ares_logs/int4slam/bin; until grep -q ALLDONE ~/ares_logs/int4slam/s6b.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=~/ares_logs/int4slam/snap_s6b; PA="0.0,0.8,90,stand;5.5,3.2,0,side;-4.0,-0.5,90,prone"; PB="9.0,-0.8,180,stand;-6.3,-1.8,180,side;1.6,4.2,90,prone"; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=77
for q in A B; do p=PA; [ $q = B ] && p=PB; n=S6_bag_$q; L=~/ares_logs/int4slam/$n; rm -rf ${L}_bag
(python3 -c "import time;time.sleep(8)"; for i in $(seq 240); do [ -f $L/up ] && break; python3 -c "import time;time.sleep(1)"; done; exec ros2 bag record -s mcap --storage-preset-profile zstd_fast --max-cache-size 500000000 -o ${L}_bag/bag /robot1/camera/image_raw /robot1/camera/depth/image_raw /robot1/camera/camera_info /robot1/odom /tf_static /clock > ~/ares_logs/int4slam/bag_$q.txt 2>&1) &
NOFILM=1 bash $B/one.sh $n "${!p}" --slam shadow --yolo finetuned --imgsz 640; kill -INT $(pgrep -f "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record .*${L}_bag") 2>/dev/null; wait; du -sh ${L}_bag; done
echo ALLDONE
