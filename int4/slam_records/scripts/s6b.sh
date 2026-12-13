B=~/ares_logs/int4slam/bin; export REPO=$(bash $B/snap.sh s6b); PB="9.0,-0.8,180,stand;-6.3,-1.8,180,side;1.6,4.2,90,prone"
for w in base finetuned; do NOFILM=1 bash $B/one.sh S6_${w}_B2 "$PB" --slam shadow --yolo $w --imgsz 640; done
echo ALLDONE
