B=~/ares_logs/int4slam/bin; until grep -q ALLDONE ~/ares_logs/int4slam/s4.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=$(bash $B/snap.sh s5); PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
bash $B/simonly.sh n2_s5 "--headless --lidar2 ray --no-people" "--slam shadow"
REC=1 bash $B/one.sh S5_recheck "$PA" --slam shadow
echo ALLDONE
