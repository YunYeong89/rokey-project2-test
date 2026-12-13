P="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; O=$W/old_code
snap(){ echo "## $1 $(date +%T)"; powerprofilesctl get; nvidia-smi --query-gpu=clocks.sm,power.draw,enforced.power.limit,temperature.gpu,utilization.gpu,clocks_throttle_reasons.active --format=csv,noheader; free -g | sed -n 2p; }
snap 시작
for v in "n2_off||" "n2_on||--slam shadow" "n2_old|$O|"; do IFS='|' read n r x <<< "$v"; REPO=$r bash $B/simonly.sh $n "--headless --lidar2 ray --no-people" "$x"; snap "$n"; done
echo ALLDONE
