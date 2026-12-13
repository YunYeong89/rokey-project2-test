# 보급로봇의 lifecycle_manager 를 켜지자마자 얼려서 (SIGSTOP) E26 의 실패를 다시 만든다
B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; export REPO=$W/snap_s15 RUNNER=run_seed.sh EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused MAXS=150 NOFILM=1
(for i in $(seq 1200); do p=$(pgrep -f "lifecycle_manager .*__ns:=/robot2" | head -1); [ -n "$p" ] && { kill -STOP $p; echo "얼림 pid $p"; break; }; python3 -c "import time;time.sleep(.1)"; done; python3 -c "import time;time.sleep(230)"; kill -CONT $p 2>/dev/null) &
P=$(python3 $REPO/int4/scenario.py 3 | cut -d'|' -f2); bash $B/one.sh S15_guardtest "$P" seed:=3 side:=fov120 yolo:=finetuned slam:=on; wait; echo GUARDDONE
