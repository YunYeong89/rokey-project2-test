# 실물 코드 변경 요약 (feature/real-sim-fixes, 2b02cda 기준)

PR #10(`2b02cda`, 상자 벽 피하기)의 실물 코드에, `sim/motion_plan.py`(시뮬레이션 전용)에만 있던 동작 일부를 옮기고 시뮬레이션에서 찾은 문제를 고쳤습니다.
**실제 팔에서는 아직 한 번도 돌리지 않았습니다.** 확인은 가상 팔(`SimArm`), 두산 에뮬레이터(DRCF, `mode:=virtual`), 로봇 메시 충돌 검사(`sim/collision.py`)로만 했습니다.
웹 계획 · 잡기 키워드 · 펩시는 이 브랜치가 아니라 `feature/web-planner` 에 있습니다.

## 커밋
| 커밋 | 내용 |
|---|---|
| `7ea3f2a` | 캔 밀기 v2 · 탁자에서 다시 잡기 · 다시잡는곳 teach · J6 보정 · 새 봉투 마커 지우기 |
| `2c245e9` | docs/real_robot_first_test.md 에 TCP 정리 |
| `a9269db` | 시뮬레이션 결과 보관 (pickplace_LLM/docs/sim_results_20261201) |
| (이번) | 상품 루프 정리 `run_steps → pick_one → pack_one`, 상자 벽 테스트를 바뀐 동작에 맞춤, 이 문서 |

## 바꾼 것
| 파일 | 무엇을 | 왜 |
|---|---|---|
| `logic/box_extra.py` (새) | **캔 한 줄 + 밀기 v2**: 콜라 · 사이다를 상자 짧은 변(150)과 나란히 눕혀 가운데 ±28mm 안에 놓고 닫은 손가락으로 벽까지 밂. 둘째는 반대쪽 벽으로. 밀기 자세는 손 방향 2가지 × 손가락 끝 높이 여러 개 중, 밀기 경로 전체에서 손이 벽과 5mm · 놓은 캔과 3mm 이상 떨어지는 것 (box_walls 손 모양 표) | 실물 코드는 눕힌 캔을 상자 가운데에만 놓을 수 있어 캔 1개 뒤에는 자리가 없었음 (RG2 몸통 ±70mm · 손목 카메라 +107mm 때문에 벽 가까이 바로 못 놓음) |
| 〃 | **탁자에 놓고 위에서 다시 잡기**: 정면으로 쥔 상품을 상자에 넣을 방법이 없으면(파인애플 등) `다시 잡는 곳`에 세워 놓고 → 손을 수평으로 130mm 빼고 → 위에서 다시 쥐어 → 상자에 수직으로 | 상자 모드에서 파인애플은 항상 건너뜀 |
| `logic/pick_place.py` | 위 두 동작을 `prepare_basket` · `_place_front_box` · `_box_poses` · `new_bag` 에 연결 | — |
| `config.py` | `BOX_CAN_ROW` · `ROW_*`, `REGRASP` · `STAGE_SPOT` · `STAGE_*` · `REGRASP_GRASP_H`, positions.json `stage_spot`, `STAGE_TAUGHT`. 끄기: `PICKPLACE_CAN_ROW=0`, `PICKPLACE_REGRASP=0` | — |
| `teach.py` | `다시잡는곳` 티칭 (`python3 teach.py 다시잡는곳`) | 실제 팔은 티칭하지 않으면 다시 잡지 않음 |
| `robot/robot_arm.py` | **J6 보정**: `ik_nearest` 가 두산 `ikin` 해의 J1 · J4 · J6 를 지금 관절과 가까운 같은 각(±360°)으로 | 에뮬레이터에서 손목이 한 바퀴 돎. `SimArm` 은 이미 `_wrap_near` 사용 |
| `logic/sim_world.py` | **새 봉투 마커 지우기** (RViz 표시만) | 새 봉투인데 예전 상품이 남아 보이고 새 상품이 번호를 덮어씀 |
| `robot_server.py` | **상품 루프 정리**: `SimBackend.pack`(가상 · 고정 매대 `--fixed-shelf`)의 반복을 `run_steps()` → `pick_one(keyword, pid)` → `pack_one(pid)` 로. 동작 그대로 (가상 팔 회귀: cola+pineapple 150.0s · cola=2 127.3s, 바꾸기 전과 같음). 카메라 경로(`RealBackend` → `run_nearest`)는 그대로 | 나중에 `pick_one` 만 팀원 잡기 코드로 바꿀 수 있게 |
| `tests/test_box_walls.py` | 기존 두 테스트는 새 기능을 끈 상태(`REGRASP=False`, `BOX_CAN_ROW=False`)에서 원래 뜻대로 + 새 테스트 3개 (가상 팔 파인애플 다시 잡기 / 실제 팔은 다시잡는곳 미티칭 시 건너뜀 / 콜라 한 줄 밀기) | `7ea3f2a` 의 동작 변경으로 두 테스트가 실패했음 |
| `tests/test_run_steps.py` (새) | 루프 순서 (집기 → 포장), 못 집으면 건너뜀, 놓기 실패면 멈춤 | — |

## 시뮬레이션 결과 (표: `pickplace_LLM/docs/sim_results_20261201/README.md`)
- 에뮬레이터 주문 10개 · 데모 3개 × 3회: MotionError 0, 같은 주문은 매번 같은 자리 · 순서
- 콜라: 충돌 없이 2개 (양쪽 벽으로 밂). 셋째 콜라는 `봉투 자리 없음`. 사이다(지름 60)는 셋째로 들어감
- 파인애플: 다시 잡기로 들어감. 매대에서 110mm 벌려 집을 때 옆 상품(간격 30mm 가정)과 −1.4mm
- 콜라 + 빼빼로: 쥔 빼빼로가 눕힌 콜라에 −16.0mm (위에서 집는 자세가 빼빼로 긴 변을 쥐는 기존 문제, 고치지 않음)
- J6: 한 번 이동에서 180° 넘는 회전 2곳 (파인애플 놓기 −181°, 빼빼로 뒤 대기 자세 +182°)

## 아직 검증 안 된 것
- **실제 팔에서 한 번도 안 돌림.** 밀기 · 다시 잡기에서 실제 캔이 미끄러지는지 · 굴러가는지 · 넘어지는지 모름
- `다시 잡는 곳` 예시값 `[330, 200, 0]` 은 시뮬레이션 배치 기준 — 실제 티칭 필요
- 파인애플 다시 잡는 높이 `REGRASP_GRASP_H = 45` 는 고정 매대 `grasp_z` 에서 가져온 값
- `MIN_PICK_Z` 는 TCP 기준 → 눕힌 빼빼로는 손가락 끝이 받침면 아래 −8mm. 수정안 `pickplace_LLM/docs/sim_results_20261201/proposals/min_pick_z_finger_tip.diff` (적용 안 함)
- 낮은 상품을 쌓을 때 손가락이 아래 상품에 파고드는 것(스팸 위 비누 4.3mm, 기존 코드)은 고치지 않음

## 시험에 쓴 것
- 에뮬레이터: `ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual` (ROS_DOMAIN_ID 75, LOCALHOST), 에뮬레이터 TCP = 플랜지 + 200mm
- 에뮬레이터 그리퍼: `gripper_virtual_node` 는 숫자 명령을 rad 로 읽음 — 시험 래퍼에서만 바꿔 보냄 (실물 코드는 그대로)
- 실행 파일 · 결과: `pickplace_LLM/docs/sim_results_20261201/`
