# 다른 노트북에서 브리지 수정 (정지 측정) 테스트

- 코드: 개인 저장소 `YunYeong89/rokey-project2-test` (비공개) 의 브랜치 `fix/bridge-control-loop` (브리지 코드 커밋 `6ef8839` + 이 문서).
  팀 저장소 (`qownsdud/ares`) 에는 올리지 않았습니다.
- **`~/ares` 폴더는 읽기만 합니다.** 새 폴더 `~/ares-bridge-test` 에서만 작업합니다.
- 주의: 이 코드는 단위 테스트만 통과했고, Isaac Sim 에서 실제로 돌려 본 적은 아직 없습니다 (2026-12-12 기준).

## 1. 필요한 것

| 파일 | git 에 있나 | 위치 | sha256 |
|---|---|---|---|
| 정책 policy.pt (HF, 235 → 12) | **없음 (직접 넣어야 함)** | `isaacpjt/policies/go2/rough_2026/policy.pt` | `3ddb62bde75edcafa2ebbe936df19b45fa5639b82b7e79e2065721bd9b1c13e5` |
| hospital_fire_disaster.usd | 있음 (clone 에 포함) | `isaacpjt/scenes/hospital_fire_disaster.usd` | `254ffd1ddb80c53fb83074e6056182922229d66b32a65281b079cd42ef5d6ab7` |
| go2_from_urdf.usd | 있음 (clone 에 포함) | `isaacpjt/assets/go2/go2_from_urdf.usd` | `a516e2be8469b3e093faf2298d9224b659e7964badae0858a79a647c93bed407` |
| go2_from_urdf_base.usd | 있음 (clone 에 포함) | `isaacpjt/assets/go2/configuration/go2_from_urdf_base.usd` | `06c3feeb7e3e3c5ea4952794536f6c17219aff894ff012aff6bcb0e4ec628c23` |
| go2_from_urdf_physics.usd | 있음 (clone 에 포함) | `isaacpjt/assets/go2/configuration/go2_from_urdf_physics.usd` | `59df9bf0d4f24b44ba397dd74607c53ff312a7070aa0bac7ddce39b3653bc66f` |
| go2_from_urdf_robot.usd | 있음 (clone 에 포함) | `isaacpjt/assets/go2/configuration/go2_from_urdf_robot.usd` | `83dfc84e5790f6da01946004cfde409df5e62db9697e2123060f8fcfd3ce9ef8` |
| go2_from_urdf_sensor.usd | 있음 (clone 에 포함) | `isaacpjt/assets/go2/configuration/go2_from_urdf_sensor.usd` | `938d3e9a2db92f1238d1ac5572fdcb325e141be38d6f367e5b4ae46642f8c4be` |

그 밖에 필요한 것
- **Isaac Sim 5.1** (기본 위치 `~/isaacsim`)
- **인터넷 (또는 이미 받아 둔 Isaac 에셋 캐시)**: 병원 장면이 건물 · 침대 등을 NVIDIA 서버 (`…/Assets/Isaac/5.1/Isaac/Environments/Hospital/`) 에서 불러옵니다.
  못 불러오면 바닥이 없어 로봇이 떨어집니다.
- (e9) 단계만: 학습 로봇 USD (`…/Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd`) 도 같은 서버에서 받습니다. (a)~(d) 에는 필요 없습니다.
  원래 PC 에 받아진 파일의 sha256: `ba171c972b987d8c8fb7157ccad2ba9c0c1fed105755d2d8af46bef96cc11c6d`

## 2. 코드 받기

비공개 저장소라 이 노트북에서도 GitHub `YunYeong89` 계정으로 로그인돼 있어야 합니다 (`gh auth status`, 안 돼 있으면 `gh auth login`).

```bash
git clone -b fix/bridge-control-loop --single-branch https://github.com/YunYeong89/rokey-project2-test.git ~/ares-bridge-test
cd ~/ares-bridge-test
git log --oneline -2        # 문서 커밋과 6ef8839 가 보이면 됨
```

`--single-branch` 는 같은 저장소의 다른 프로젝트 브랜치를 받지 않게 합니다.

## 3. 경로 설정

정책 파일 넣기 (같은 파일이 이미 있으면 복사만, `~/ares` 는 읽기만):

```bash
cd ~/ares-bridge-test
# 있을 만한 곳의 해시 확인
sha256sum ~/ares/isaacpjt/policies/go2/*/policy.pt ~/hf_policy/policy.pt 2>/dev/null
# 3ddb62bd… 로 시작하는 파일을 골라 복사
cp <찾은 경로> isaacpjt/policies/go2/rough_2026/policy.pt
echo "3ddb62bde75edcafa2ebbe936df19b45fa5639b82b7e79e2065721bd9b1c13e5  isaacpjt/policies/go2/rough_2026/policy.pt" | sha256sum -c
```

같은 파일이 없으면 원래 PC 의 `~/hf_policy/policy.pt` 를 USB 등으로 옮깁니다. 해시가 다르면 다른 정책이라 결과를 비교할 수 없습니다.

Isaac Sim 이 `~/isaacsim` 이 아니면:

```bash
export ISAACSIM_DIR=/실제/isaacsim/경로
```

코드 안의 나머지 경로는 저장소 기준 상대 경로라 바꿀 것이 없습니다.

GPU 없이 되는 확인 (몇 초):

```bash
bash isaacpjt/scripts/tests/run_usd_tests.sh      # 16 passed (시스템에 python3-pytest 필요)
```

## 4. 측정

먼저 다른 Isaac Sim · 학습이 꺼져 있는지 확인합니다 (`nvidia-smi`). `~/isaacsim` 에서 도는 것은 스크립트가 찾아서 멈추지만,
`ISAACSIM_DIR` 을 바꾼 경우에는 찾지 못합니다.

**ROS 는 쓰지 않습니다.** 측정 스크립트가 `--no-ros` 로 실행해 노드를 만들지 않으므로, 도메인 101 · 102 의 로봇과 섞이지 않습니다.

```bash
cd ~/ares-bridge-test
# 먼저 하나만: 실행이 되는지 확인
python3 isaacpjt/scripts/check/stand_check.py --steps 0 --out ~/ares_bridge_test_results
# 나머지
python3 isaacpjt/scripts/check/stand_check.py --steps a,b,c,d --out ~/ares_bridge_test_results
```

단계마다 bare 장면, 로봇 한 대, cmd = 0, 시뮬레이션 30 초이고 화면 없이 돕니다. 앞 단계 옵션을 유지한 채 하나씩 더합니다.

| 단계 | 내용 | 브리지 옵션 |
|---|---|---|
| 0 | 수정 전 동작 | `--stand-gate` |
| a | (a) 정지 게이트 제거 | (없음) |
| b | (a)+(b) 발 마찰 0.8/0.6 | `--match-train-friction` |
| c | (a)+(b)+(c) 물리 직후 관측 · 정책 | 위 + `--control-loop post` |
| d | (a)~(d) DCMotor, PhysX 게인 0 | 위 + `--actuator dcmotor` |

단계 0 은 새 코드에서 옵션으로 이전 동작을 켠 것입니다.
첫 실행은 장면을 내려받느라 오래 걸릴 수 있습니다. 420 초 안에 안 끝나면 중단되므로 `--timeout 1200` 을 붙입니다.

선택 — 물리 설정을 학습에 맞추는 단계 (e1 ~ e9, 앞 항목에 하나씩 더함):

```bash
python3 isaacpjt/scripts/check/stand_check.py --steps e1,e2,e3,e4,e5,e6,e7,e8,e9 --out ~/ares_bridge_test_results
```

화면으로 보고 싶을 때 (단계 d 예시, Ctrl-C 로 종료):

```bash
isaacpjt/scripts/run_multi_bridge.sh --no-fire --no-ros --robots 1 --spawns "-4.8,4.0,0.0" --clear-debris bare \
  --match-train-friction --control-loop post --actuator dcmotor
```

## 4-1. 지정 조합 R1 ~ R5 (2026-12-12 추가)

```bash
cd ~/ares-bridge-test && git pull
python3 isaacpjt/scripts/check/stand_check.py --combo R1,R2,R3,R4,R5,R5b --out ~/ares_bridge_test_results
```

| 조합 | 켠 항목 |
|---|---|
| R1 | a + b, c, d, e2, e5, e6, e8, e9 |
| R2 | R1 - d |
| R3 | R1 - c |
| R4 | R1 + 병원 대신 평평한 ground plane (`--ground-plane`) |
| R5 | R1 + e7 을 1000 **rad/s** 로 해석 (57295.8 deg/s) |
| R5b | R1 + e7 **학습 값 그대로** (1000 deg/s = 17.5 rad/s) |

- 결과 표: `~/ares_bridge_test_results/RESULT_COMBO.md` (하나 끝날 때마다 갱신). 정책은 기본 HF (`rough_2026/policy.pt`) 입니다.
- 직접 만든 조합: `--combo "my1=b+d+e2+e9"` (a 는 항상 켜짐. 이름: b c d e1~e9 e7r plane).
- e7 단위: Isaac Lab · PhysX 모두 deg/s 이고 학습도 1000 deg/s 를 그대로 썼습니다. 단위 오류가 아니라서 R5 · R5b 로 둘 다 잽니다.

## 5. 결과 기록

표는 자동으로 만들어집니다: `~/ares_bridge_test_results/RESULT.md` (표만 다시: 같은 명령에 `--summarize`).

| 지표 | 뜻 | 합격 |
|---|---|---|
| 종아리 std | 다리 4 개 종아리 관절각 std 의 평균 (처음 2 초 제외) | ≤ 0.05 |
| 몸 높이 | 평균 | 0.30 ~ 0.31 m |
| yaw 변화 | 시작에서 가장 크게 벗어난 각 | ≤ 5° |
| 넘어짐 | 횟수 | 0 |

기준값 (Isaac Lab): 종아리 std 0.027, 몸 높이 0.310 m.

원래 PC 로 가져올 것: `RESULT.md`, `*.json` (원자료 · 실제 물리 값), 문제가 있으면 `*.log`.
PC 이름과 GPU (`nvidia-smi -L`) 도 함께 적어 주세요. 물리는 CPU 로 계산하므로 CPU 가 다르면 숫자가 조금 다를 수 있습니다.

## 6. 안 될 때

- `결과 JSON 없음, 로그 확인` → `~/ares_bridge_test_results/<단계>.log` 끝부분을 봅니다.
- `policy.pt` 를 못 찾음 → 3 번 복사 확인.
- 시작하자마자 넘어짐이 반복되고 높이가 크게 음수 → 병원 장면을 못 받은 것 (인터넷 확인).
