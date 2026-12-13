# one.sh <이름> <사람> <run.py 인자...> : 전체 시나리오 1번.  환경변수: REPO(다른 코드) SIMX(시뮬 인자) REC=1(Isaac 뷰포트 녹화) NOFILM=1(화면 · 지도도 안 찍음) MAPT(SLAM 지도 토픽) EVAL(slam_eval 인자) MAXS(최대 초)
n=$1; ppl=$2; B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; L=$W/$n; FREE=$(df --output=avail -BG $W | tail -1 | tr -dc 0-9); [ "$FREE" -lt 20 ] && { echo "디스크 ${FREE} GB, 그만둠"; exit 1; }
rm -rf $L; bash $B/${RUNNER:-run.sh} "$@" || { echo "$n 켜지 못함"; tmux kill-session -t int4slam 2>/dev/null; exit 1; }
cd ~/ares-int4; source /opt/ros/jazzy/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=77
python3 int4/tools/slam_eval.py $L $EVAL > $L/eval.txt 2>&1 &
[ -z "$NOFILM" ] && { python3 int4/tools/map_film.py $L mapframes --ros-args -r /map:=${MAPT:-/map} > $L/film.txt 2>&1 & }
python3 int4/tools/perf_log.py --out $L/perf.csv > $L/perf.txt 2>&1 &
python3 $B/watch.py $L > /dev/null 2>&1 & K=$!
(while :; do nvidia-smi --query-gpu=clocks.sm,power.draw,temperature.gpu,utilization.gpu,clocks_throttle_reasons.active --format=csv,noheader,nounits; python3 -c "import time;time.sleep(5)"; done > $L/gpu.csv) & G=$!
[ -n "$REC" ] && { echo $L/isaac.mp4 > $L/rec.ctl; }
python3 -c "import time;time.sleep(10)"; node int4/tools/web_driver.mjs $L http://localhost:5175 ${MAXS:-1300} 1 > $L/web.out 2>&1
[ -n "$REC" ] && { rm -f $L/rec.ctl; python3 -c "import time;time.sleep(6)"; }
kill $K $G; python3 -c "import time;time.sleep(2)"; bash $B/off.sh $n; echo DONE > $L/done; echo "$n $(tail -1 $L/perf.txt)"; python3 int4/tools/summary.py "$ppl"=$L | tail -1
