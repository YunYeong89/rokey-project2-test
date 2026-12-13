B=~/ares_logs/int4slam/bin; export REPO=$(bash $B/snap.sh s3); PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"; PB="-6.3,-1.8,0;1.6,4.2,90;9.0,-0.8,180"
bash $B/simonly.sh n2_ray "--headless --lidar2 ray --lidar1 ray --no-people" "--slam shadow"
NOFILM=1 SIMX="--lidar1 ray" bash $B/one.sh S3_rayA "$PA" --slam shadow
NOFILM=1 SIMX="--lidar1 rtx" bash $B/one.sh S3_rtxA "$PA" --slam shadow
NOFILM=1 SIMX="--lidar1 ray" bash $B/one.sh S3_rayB "$PB" --slam shadow
NOFILM=1 SIMX="--lidar1 rtx" bash $B/one.sh S3_rtxB "$PB" --slam shadow
REC=1 SIMX="--lidar1 ray" bash $B/one.sh S3_rayA_film "$PA" --slam shadow
echo ALLDONE
