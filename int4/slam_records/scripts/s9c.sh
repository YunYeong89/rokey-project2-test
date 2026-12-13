B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; until grep -q RTFDONE $W/s10.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=$W/snap_s9c
for i in 4 5; do [ $i = 5 ] && export REC=1; bash $B/one.sh S9_nav2_$i "0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90" --slam shadow --explore nav2; done
echo ALLDONE
