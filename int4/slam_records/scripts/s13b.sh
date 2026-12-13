B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; until grep -q RTFDONE $W/s13a.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=$W/snap_s13 EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused NOFILM=1; Y="--slam on --yolo finetuned --imgsz 640"
C="-7.0,-2.1,180;1.5,-2.1,180;3.7,6.0,90"; D="1.2,5.0,0;-11.1,0.1,90;-2.6,4.9,0"
r(){ rm -f $W/ares_maps/* 2>/dev/null; echo "## $1 $(date +%T)"; [ -z "$REC" ] || unset NOFILM; bash $B/one.sh $1 "$2" $Y --side $3; }
r S13_C_off "$C" off; r S13_C_turn "$C" turn; r S13_D_off "$D" off; r S13_D_turn "$D" turn; echo HALF
r S13_C_fov "$C" fov120; r S13_D_fov "$D" fov120; echo FOVDONE
