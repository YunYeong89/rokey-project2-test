# run_split.sh <이름> <사람> <run.py 인자...> : PC 두 대인 척 tmux 두 개로. A_ONLY, B_ONLY
n=$1; ppl=$2; shift 2; L=~/ares_logs/int4slam/$n; mkdir -p $L; rm -f $L/up
[ -n "$(pgrep -f '^python3 int4/run.py')" ] && { echo "이미 도는 실행이 있음"; exit 1; }
go(){ tmux new-session -d -s $1 "cd $REPO && export ROS_DOMAIN_ID=77 && python3 int4/run.py --log $L --note $L/restarts.md --stack full --only $2 --sim '--headless --lidar2 ray $SIMX --people=$ppl' $3 > $L/sup_$1.log 2>&1"; for i in $(seq 240); do [ -f $L/up ] && break; python3 -c "import time;time.sleep(1)"; done; echo "$1 up ${i}s"; rm -f $L/up; }
go int4slam $A_ONLY "$*"; go int4slamB $B_ONLY "$*"; touch $L/up
