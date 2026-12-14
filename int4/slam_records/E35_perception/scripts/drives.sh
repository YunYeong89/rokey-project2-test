#!/bin/bash
# drives.sh "<구성들>" "<seed 들>" : seed 마다 구성을 차례로. 이미 있는 기록은 건너뛰고, 06:00 이 지나면 새로 시작하지 않는다
D=$(cd "$(dirname "$0")" && pwd)
for s in $2; do for k in $1; do
  h=$(date +%H); [ "$((10#$h))" -ge 6 ] && [ "$((10#$h))" -lt 20 ] && { echo "06:00 지남, 그만"; exit; }
  [ -d ~/ares_logs/percep/${k}_s$s ] || python3 "$D/drive.py" $k $s; done; done; echo ALLDONE
