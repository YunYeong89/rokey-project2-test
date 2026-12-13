B=~/ares_logs/int4slam/bin; export REPO=$(bash $B/snap.sh s6); PA="0.0,0.8,90,stand;5.5,3.2,0,side;-4.0,-0.5,90,prone"; PB="9.0,-0.8,180,stand;-6.3,-1.8,180,side;1.6,4.2,90,prone"
bash $B/simonly.sh n2_s6 "--headless --lidar2 ray --no-people" "--slam shadow"
for w in finetuned base; do for q in A B; do p=PA; [ $q = B ] && p=PB; NOFILM=1 bash $B/one.sh S6_${w}_$q "${!p}" --slam shadow --yolo $w --imgsz 640; done; done
REC=1 bash $B/one.sh S6_finetuned_A_film "$PA" --slam shadow --yolo finetuned --imgsz 640
echo ALLDONE
