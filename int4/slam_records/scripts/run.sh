# run.sh <이름> <사람> <run.py 추가 인자...> : 켜고 기다림
n=$1; ppl=$2; shift 2; L=~/ares_logs/int4slam/$n; mkdir -p $L; rm -f $L/up $L/done
[ -n "$(pgrep -f '^python3 int4/run.py')" ] && { echo "이미 도는 실행이 있음"; exit 1; }
tmux new-session -d -s int4slam -n sim "cd ~/ares-int4 && export ROS_DOMAIN_ID=77 && python3 int4/run.py --log $L --note $L/restarts.md --stack full --sim '--headless --lidar2 ray --people=$ppl' $* > $L/sup.log 2>&1"
for i in $(seq 240); do [ -f $L/up ] && break; grep -q Traceback $L/sim.log 2>/dev/null && { tail -5 $L/sim.log; exit 1; }; python3 -c "import time;time.sleep(1)"; done; echo "up ${i}s"
