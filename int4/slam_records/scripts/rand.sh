# 무작위 배치: 씨앗 1~4 는 선 사람, 5~6 은 자세를 섞어서. 추천 설정
B=~/ares_logs/int4slam/bin; export REPO=~/ares_logs/int4slam/snap_s6b EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused
for s in 1 2 3 4 5 6; do m=; [ $s -ge 5 ] && m=mix; P=$(python3 $B/randppl.py $s 3 $m); echo "씨앗 $s: $P"; R=; F=1; [ $s = 5 ] && { R=1; F=; }; REC=$R NOFILM=$F bash $B/one.sh R_seed$s "$P" --slam on --yolo finetuned --imgsz 640; done
echo ALLDONE
