#!/usr/bin/env bash
# Go2 rough 정책 학습 (Isaac Lab 3.0.0rc1 + Isaac Sim 6.1, PhysX) + 바닥 마찰 랜덤화 0.4~1.2 (팀 설계 문서 값).
#
# 바닥 마찰 랜덤화 구현: 지형 material 은 모든 env 가 하나 (1.0/1.0, combine multiply) 라서 env 마다 다르게 할 수 없다.
# 로봇 material 랜덤화 (events.physics_material, startup) 범위를 0.4~1.2 로 두면 multiply 로
# 발-바닥 마찰 = 1.0 × (0.4~1.2) 가 env 마다 달라진다 (Isaac Lab 의 표준 방법). 운동 ≤ 정지 (make_consistent).
#
# 예: run_train_go2.sh                       # 4096 env, 1500 iteration, seed 1 (HF 정책과 같은 설정)
#     run_train_go2.sh --max_iterations 300  # 짧게
# 결과: ~/ares_logs/train/logs/rsl_rl/unitree_go2_rough/<시각>/ (model_*.pt, params/env.yaml, exported/)
PY="${ISAACLAB_PYTHON:-$HOME/il/bin/python}"
[ -x "$PY" ] || { echo "Isaac Lab venv 없음: $PY (run_play_policy.sh 의 설치 명령 참고)"; exit 1; }
if pgrep -f "^$HOME/isaacsim/kit/python/bin/python3|^$HOME/il/bin/python" >/dev/null; then
  echo "다른 Isaac 실행 중. 끝난 뒤에 다시 실행하세요."; exit 3
fi
OUT="${ARES_TRAIN_DIR:-$HOME/ares_logs/train}"; mkdir -p "$OUT"; cd "$OUT"
export OMNI_KIT_ACCEPT_EULA=YES
unset PYTHONPATH
ARGS=(--rl_library rsl_rl --task Isaac-Velocity-Rough-UnitreeGo2 --num_envs 4096 --max_iterations 1500 --seed 1)
OVR=(physics=isaacsim_physx
     "env.events.physics_material.params.static_friction_range=[0.4,1.2]"
     "env.events.physics_material.params.dynamic_friction_range=[0.4,1.2]"
     env.events.physics_material.params.make_consistent=true)
echo "[train] $PY -m isaaclab train ${ARGS[*]} $* ${OVR[*]}  (cwd $OUT)"
exec "$PY" -m isaaclab train "${ARGS[@]}" "$@" "${OVR[@]}"
