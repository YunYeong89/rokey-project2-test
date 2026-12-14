#!/bin/bash
# 배치 3가지 (int4-bench scenario.py 의 seed 1~3) × 정책 2가지. 끝난 것은 건너뛴다. 06:00 뒤에는 새로 켜지 않는다
H=$(cd "$(dirname "$0")" && pwd)
P1="3.68,-1.32,296,prone;8.33,0.78,98,prone;-0.67,-1.42,109,stand"; S1="-9.57,1.38,342;7.23,4.78,12"
P2="5.98,0.68,293,side;8.28,4.33,357,stand;5.08,-1.82,200,stand"; S2="8.63,6.33,39;0.73,-0.67,107"
P3="5.33,-1.12,288,prone;-7.82,2.98,14,stand;7.63,1.48,95,stand"; S3="5.63,5.88,64;-0.57,-1.57,85"
for s in 1 2 3; do for q in mixed74k rough_fast; do n=m_${q}_s$s; [ -f ~/ares_logs/policy/$n/done ] && continue; [ "$(date +%Y%m%d%H%M)" -ge 202612150600 ] && { echo "06:00 지남"; exit; }
  p=P$s; r=S$s; bash "$H/mission.sh" $n $q "${!p}" "${!r}"; done; done; echo ALLDONE
