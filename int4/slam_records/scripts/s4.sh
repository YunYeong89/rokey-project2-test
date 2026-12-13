B=~/ares_logs/int4slam/bin; export REPO=$(bash $B/snap.sh s4); PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; PB="-6.3,-1.8,0;1.6,4.2,90;9.0,-0.8,180"; export EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused
bash $B/simonly.sh n2_s4 "--headless --lidar2 ray --no-people" "--slam on"
NOFILM=1 bash $B/one.sh S4_onA "$PA" --slam on
NOFILM=1 bash $B/one.sh S4_onB "$PB" --slam on
REC=1 bash $B/one.sh S4_onA_film "$PA" --slam on
echo ALLDONE
