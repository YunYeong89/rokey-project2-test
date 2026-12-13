B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; export REPO=$W/snap_s15b RUNNER=run_seed_esc.sh EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused; O="seed:=3 side:=fov120 yolo:=finetuned slam:=on"; P=$(python3 $REPO/int4/scenario.py 3 | cut -d'|' -f2)
export SPAWN="5.63,5.88,64;-1.08,0.865,164.6" MAXS=200 NOFILM=1
echo "## trap_off $(date +%T)"; ESC=0 bash $B/one.sh S15_trap_off "$P" $O; echo "## trap_on $(date +%T)"; ESC=1 bash $B/one.sh S15_trap_on "$P" $O; echo TRAPDONE
unset SPAWN NOFILM; export MAXS=900 REC=1; echo "## seed3 다시 $(date +%T)"; ESC=1 bash $B/one.sh S15_seed3_esc "$P" $O; echo ESCDONE
