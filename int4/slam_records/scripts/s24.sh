B=~/ares_logs/int4slam/bin; W=~/ares_logs/int4slam; export REPO=$W/snap_esc EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused; PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
REC=1 bash $B/one.sh S24_escape "$PA" --slam on; echo FIRST
SIMX="--spawns=2.0,12.5,1.5;8.0,-1.6,3.1416" NOFILM=1 MAXS=150 bash $B/one.sh S24_outside "$PA" --slam off; echo ALLDONE
