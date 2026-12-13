B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; until grep -q ALLDONE $W/s9b.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=$W/snap_s10
bash $B/simonly.sh s10_off "--headless --lidar2 ray"; bash $B/simonly.sh s10_on "--headless --lidar2 ray --state-topics"
export REPO=$W/snap_s11
bash $B/simonly.sh s11_off "--headless --lidar2 ray"; bash $B/simonly.sh s11_on "--headless --lidar2 ray --head-cam"
echo RTFDONE
