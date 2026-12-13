B=~/ares_logs/int4slam/bin; export REPO=$(bash $B/snap.sh s9); PA="0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
NOFILM=1 bash $B/one.sh S9_nav2_1 "$PA" --slam shadow --explore nav2
echo FIRST
NOFILM=1 bash $B/one.sh S9_dwa_1 "$PA" --slam shadow
NOFILM=1 bash $B/one.sh S9_nav2_2 "$PA" --slam shadow --explore nav2
REC=1 bash $B/one.sh S9_dwa_2 "$PA" --slam shadow
echo ALLDONE
