# full.sh <이름> <사람> <run.py 인자...> : 전체 시나리오 한 번 + 기록. 환경변수 MAPT(SLAM 지도 토픽) EVAL(slam_eval 인자)
n=$1; ppl=$2; B=~/ares_logs/int4slam/bin; L=~/ares_logs/int4slam/$n; bash $B/run.sh "$@" || exit 1
cd ~/ares-int4; source /opt/ros/jazzy/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=77
python3 int4/tools/slam_eval.py $L $EVAL > $L/eval.txt 2>&1 &
python3 int4/tools/map_film.py $L mapframes --ros-args -r /map:=${MAPT:-/slam/map} > $L/film.txt 2>&1 &
python3 int4/tools/perf_log.py --out $L/perf.csv > $L/perf.txt 2>&1 &
python3 -c "import time;time.sleep(10)"; node int4/tools/web_driver.mjs $L http://localhost:5175 1300 1 > $L/web.out 2>&1
python3 -c "import time;time.sleep(3)"; bash $B/off.sh $n; echo DONE > $L/done
