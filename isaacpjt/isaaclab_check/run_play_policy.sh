#!/usr/bin/env bash
# Isaac Lab 공식 환경 (Isaac Lab 3.0.0rc1 + Isaac Sim 6.1, 정책 학습 버전) 에서 HF Go2 rough 정책을 돌린다.
# 설치 (한 번): uv venv --python 3.12 ~/il && uv pip install --python ~/il/bin/python --prerelease=allow \
#   --index https://pypi.nvidia.com --index-strategy unsafe-best-match "isaaclab[rsl-rl,isaacsim]==3.0.0rc1"
# 예: run_play_policy.sh --terrain flat --num_envs 4 [--video]
# 결과: ~/ares_logs/policy_check/isaaclab_<terrain>_summary.{csv,json}, env 별 CSV, (--video) mp4
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${ISAACLAB_PYTHON:-$HOME/il/bin/python}"
[ -x "$PY" ] || { echo "Isaac Lab venv 없음: $PY (위 설치 명령 참고)"; exit 1; }
# GPU 겹치지 않게: 다른 Isaac Sim / Isaac Lab 이 돌고 있으면 시작하지 않는다
if pgrep -f "^$HOME/isaacsim/kit/python/bin/python3|^$HOME/il/bin/python" >/dev/null; then
  echo "다른 Isaac 실행 중. 끝난 뒤에 다시 실행하세요."; exit 3
fi
export OMNI_KIT_ACCEPT_EULA=YES
unset PYTHONPATH          # Isaac Sim 5.1 / ROS 의 python 경로가 섞이지 않게
exec "$PY" "$HERE/play_policy_isaaclab.py" "$@"
