B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; until grep -q GENDONE $W/s16.out 2>/dev/null; do python3 -c "import time;time.sleep(3)"; done
export REPO=$W/snap_s14 EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused; Y="--slam on --yolo finetuned --imgsz 640"
PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; PB="-6.3,-1.8,0;1.6,4.2,90;9.0,-0.8,180"
for q in "A_one_1|$PA|one_side" "B_one_1|$PB|one_side" "B_both_1|$PB|both" "A_one_2|$PA|one_side" "B_one_2|$PB|one_side" "B_both_2|$PB|both"; do
 [ $(date +%-H) -ge 6 ] && [ $(date +%-H) -lt 12 ] && break
 IFS='|' read n p m <<< "$q"; echo "## S14_$n $(date +%T)"; case $n in *_1) unset NOFILM; REC=1 bash $B/one.sh S14_$n "$p" $Y --wall-mode $m;; *) NOFILM=1 bash $B/one.sh S14_$n "$p" $Y --wall-mode $m;; esac; done; echo WALLDONE
