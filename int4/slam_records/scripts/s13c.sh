B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; until grep -q FOVDONE $W/s13b.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=$W/snap_s13 EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused NOFILM=1; Y="--slam on --yolo finetuned --imgsz 640"
C="-7.0,-2.1,180;1.5,-2.1,180;3.7,6.0,90"; D="1.2,5.0,0;-11.1,0.1,90;-2.6,4.9,0"
for q in "S13_C_head|$C" "S13_D_head|$D"; do echo "## ${q%%|*} $(date +%T)"; bash $B/one.sh ${q%%|*} "${q#*|}" $Y --side head; done; echo HEADDONE
