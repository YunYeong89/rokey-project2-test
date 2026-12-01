#!/bin/bash
# 에뮬레이터 로봇 서버에 주문을 차례로 보냄 (도메인 75): send_orders.sh 'cola=1' 'cola=1,cider=1' ...
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for o in "$@"; do echo "### $o"; s=$(date +%s); timeout 600 bash "$HERE/order75.sh" "$o" 2>&1 | grep -v -i warn | tail -3; echo "sec=$(( $(date +%s)-s ))"; done
