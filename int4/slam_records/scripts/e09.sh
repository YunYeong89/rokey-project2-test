P="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; O=$W/old_code
env_log(){ echo "## $1 $(date +%T)"; powerprofilesctl get 2>/dev/null; cat /sys/class/power_supply/A*/online 2>/dev/null; pgrep -af "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag" | wc -l; nvidia-smi --query-gpu=clocks.sm,power.draw,power.limit,temperature.gpu,utilization.gpu,clocks_throttle_reasons.active --format=csv,noheader; ps aux --sort=-%cpu | awk 'NR>1&&NR<6{print $3,$11}' | cut -c1-70; }
gpu(){ while :; do nvidia-smi --query-gpu=clocks.sm,power.draw,temperature.gpu,utilization.gpu,clocks_throttle_reasons.active --format=csv,noheader,nounits; python3 -c "import time;time.sleep(5)"; done > $W/gpu_$1.csv; }
env_log 시작
for v in "s_off||" "s_on||--slam shadow" "s_old|$O|"; do IFS='|' read n r x <<< "$v"; REPO=$r bash $B/simonly.sh $n "--headless --lidar2 ray --no-people" "$x"; done
for v in "off2||--slam off" "on2||--slam shadow" "old8|$O|"; do IFS='|' read n r x <<< "$v"; rm -rf $W/$n; gpu $n & G=$!; REPO=$r MAPT=$([ $n = on2 ] && echo /slam/map || echo /map) bash $B/full.sh $n "$P" $x; kill $G; env_log "$n 끝"; tail -1 $W/$n/perf.txt; done
nvidia-smi --query-compute-apps=pid --format=csv,noheader
