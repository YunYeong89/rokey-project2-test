#!/usr/bin/env bash
# 터미널 1 (min_vx 0.43 시험): 1_bridge.sh 와 같고 최소 전진 속도만 다르다. 2_mission_043.sh 와 꼭 짝으로
exec ~/ares_int_run/1_bridge.sh --cmd-min-vx 0.43 "$@"
