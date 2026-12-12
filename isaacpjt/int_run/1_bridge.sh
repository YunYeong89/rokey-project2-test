#!/usr/bin/env bash
# 터미널 1: Isaac 브리지 (Go2 2대). 추가 옵션은 뒤에 붙인다. 끌 때는 Ctrl+C
export ARES_ROS_DOMAIN_ID="${ARES_ROS_DOMAIN_ID:-101}"
G="${GAIT_DIR:-$HOME/ares_logs/int1_gait}"; mkdir -p ~/ares_logs
[ -e "$G" ] && mv "$G" "${G}_$(date -r "$G" +%H%M%S)"       # 앞 실행 기록 보존
L="${BRIDGE_LOG:-$HOME/ares_logs/int1_bridge.log}"; [ -e "$L" ] && mv "$L" "${L%.log}_$(date -r "$L" +%H%M%S).log"
trap '' INT                                                    # Ctrl+C 는 브리지가 받고, 로그는 끝까지 남긴다
( trap - INT; exec ~/ares-bridge-test/isaacpjt/scripts/run_multi_bridge.sh \
  --robots 2 --names robot1,robot2 --spawns "6.5,6.5,0;17.0,5.0,2.6" \
  --policy ~/ares_int_run/policy_nvidia/policy.pt \
  --match-train-friction --control-loop post --actuator dcmotor --match-train ext_forces,damping,depenetration,solver,asset \
  --clear-debris bare --no-fire --no-follow-cam \
  --cmd-smooth skip-arc --fall-reset inplace --gait-log "$G" "$@" ) 2>&1 | tee "$L"
