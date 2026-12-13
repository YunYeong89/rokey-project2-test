B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; until grep -q HEADDONE $W/s13c.out; do python3 -c "import time;time.sleep(3)"; done
export REPO=$W/snap_s13 EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused; Y="--slam on --yolo finetuned --imgsz 640"; PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
for k in 1 2; do for s in off turn fov120; do n=S13_A_${s}_$k; echo "## $n $(date +%T)"; if [ $k = 1 ]; then REC=1 bash $B/one.sh $n "$PA" $Y --side $s; else NOFILM=1 bash $B/one.sh $n "$PA" $Y --side $s; fi; done; done; echo ADONE
