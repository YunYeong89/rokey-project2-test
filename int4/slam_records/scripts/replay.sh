# replay.sh <이름> <기록> <배속> <도메인> [키=값 ...] : 기록을 재생해 SLAM 설정만 시험 (시뮬레이터 없음)
n=$1; bag=$2; rate=$3; export ROS_DOMAIN_ID=$4; shift 4; L=~/ares_logs/int4slam/replay/$n; mkdir -p $L; rm -f $L/*; source /opt/ros/jazzy/setup.bash; cd ~/ares-int4
python3 - $L/p.yaml "$@" <<'P'
import sys,yaml
c=yaml.safe_load(open("int4/config/slam_int4.yaml")); d=c["slam_toolbox"]["ros__parameters"]
for a in sys.argv[2:]: k,v=a.split("=",1); d[k]=yaml.safe_load(v)
yaml.safe_dump(c,open(sys.argv[1],"w"))
P
if [ -n "$X" ]; then python3 ~/ares_logs/int4slam/bin/xform.py $X & XP=$!; fi
setsid ros2 launch int4/slam.launch.py params:=$L/p.yaml > $L/slam.log 2>&1 & P=$!
python3 int4/tools/slam_eval.py $L --mapper /none > $L/eval.txt 2>&1 & E=$!
python3 -c "import time;time.sleep(4)"; ros2 bag play $bag -r $rate > $L/play.txt 2>&1 < /dev/null
kill $XP 2>/dev/null; kill -INT $E; kill -INT -- -$P; wait $E 2>/dev/null; python3 ~/ares_logs/int4slam/bin/show1.py $L
