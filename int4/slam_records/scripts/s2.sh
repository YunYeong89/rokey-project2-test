P="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; B=~/ares_logs/int4slam/bin
until grep -q ALLDONE ~/ares_logs/int4slam/s1_full.out; do python3 -c "import time;time.sleep(3)"; done
bash $B/simonly.sh n2_s2 "--headless --lidar2 ray --no-people" "--slam shadow"
REC=1 bash $B/one.sh S2_run1 "$P" --slam shadow
echo ALLDONE
