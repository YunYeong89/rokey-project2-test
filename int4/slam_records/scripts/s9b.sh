B=~/ares_logs/int4slam/bin; until grep -q ALLDONE ~/ares_logs/int4slam/s9.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=~/ares_logs/int4slam/snap_s9; REC=1 bash $B/one.sh S9_nav2_3 "0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90" --slam shadow --explore nav2
echo ALLDONE
