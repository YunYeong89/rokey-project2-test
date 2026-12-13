# s15.sh <launch 추가 인자> : 씨앗 1 ~ 10. 1 과 2 는 녹화, 06:00 이후에는 새로 시작하지 않는다
B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; export REPO=$W/snap_s15 RUNNER=run_seed.sh EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused MAXS=900
for s in ${SEEDS:-1 2 3 4 5 6 7 8 9 10}; do h=$(date +%-H%M); [ $h -ge 550 ] && [ $h -lt 1200 ] && { echo "시간 끝"; break; }
 P=$(python3 $REPO/int4/scenario.py $s | cut -d'|' -f2); echo "## S15_seed$s $(date +%T) $P"
 if [ $s -le 2 ]; then export REC=1; unset NOFILM; else unset REC; export NOFILM=1; fi; bash $B/one.sh S15_seed$s "$P" seed:=$s "$@"; done; echo SEEDDONE
