# e08.sh slam|rtab <도메인> : shadow3 기록을 실제 속도로 재생
k=$1; export ROS_DOMAIN_ID=$2; L=~/ares_logs/int4slam/e08_$k; rm -rf $L; mkdir -p $L; source /opt/ros/jazzy/setup.bash; cd ~/ares-int4; cp ~/ares_logs/int4slam/shadow3/mapper.npz $L/
if [ $k = slam ]; then setsid ros2 launch int4/slam.launch.py > $L/node.log 2>&1 & else setsid int4/tools/rtabmap_shadow.sh $L/rtabmap.db > $L/node.log 2>&1 & fi; P=$!
python3 int4/tools/slam_eval.py $L --mapper /none > $L/eval.txt 2>&1 & E=$!
python3 -c "import time;time.sleep(5)"; ros2 bag play ~/ares_logs/int4slam/shadow3/bag -r 1 --read-ahead-queue-size 2000 > $L/play.txt 2>&1 < /dev/null; python3 -c "import time;time.sleep(5)"
kill -INT $E; wait $E 2>/dev/null; kill -INT -- -$P; python3 -c "import time;time.sleep(5)"; python3 ~/ares_logs/int4slam/bin/show1.py $L; tail -1 $L/graph.csv; tail -3 $L/node.log
