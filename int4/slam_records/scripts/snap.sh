# snap.sh <이름> : 지금 코드를 얼려 둔 사본을 만든다 (주행 중에 작업 폴더를 고쳐도 되게). 경로를 출력
D=~/ares_logs/int4slam/snap_$1; mkdir -p $D; rsync -a --delete --exclude .git --exclude __pycache__ --exclude ares_maps --exclude docs ~/ares-int4/ $D/; echo $D
