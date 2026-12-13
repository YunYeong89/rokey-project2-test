# 시험용 사본: (5.5,3.2) 사람의 hits 를 2 로 묶어 '다시 보러 가기' 를 일부러 일으킨다. 사본에는 기지 칸 수정 (was2) 도 있어 --slam on 으로 함께 본다
B=~/ares_logs/int4slam/bin; export REPO=~/ares_logs/int4slam/snap_s5b EVAL="--map /map --mapper /map_fused --tf /tf --pose /slam/pose" MAPT=/map_fused
bash $B/simonly.sh n2_s5b "--headless --lidar2 ray --no-people" "--slam on"
REC=1 bash $B/one.sh S5b_forced "0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90" --slam on
echo ALLDONE
