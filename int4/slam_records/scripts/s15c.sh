# 확인용 새 씨앗 11 ~ 20: s15 와 같은 설정 + 빼내기 · 감시 켬
B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; export REPO=$W/snap_s15b RUNNER=run_seed_esc.sh ESC=1 EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused MAXS=900 NOFILM=1
for s in 11 12 13 14 15 16 17 18 19 20; do h=$(date +%-H%M); [ $h -ge 535 ] && [ $h -lt 1200 ] && { echo "시간 끝"; break; }
 P=$(python3 $REPO/int4/scenario.py $s | cut -d'|' -f2); echo "## S15c_seed$s $(date +%T) $P"; bash $B/one.sh S15c_seed$s "$P" seed:=$s side:=fov120 yolo:=finetuned slam:=on; done; echo CHECKDONE
