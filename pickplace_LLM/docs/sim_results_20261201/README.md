# 시뮬레이션 결과 (2026-12-01, feature/real-sim-fixes `7ea3f2a`)

실제 팔은 움직이지 않았습니다. 두산 에뮬레이터(DRCF, `mode:=virtual`) + 실물 코드 경로(`robot_server --fixed-shelf` = `FixedShelfBackend` + `DoosanArm`), 가상 팔(`SimArm`), 로봇 메시 충돌 검사(`sim/collision.py` 메시)로만 확인했습니다.

- 상자: 안쪽 중심 (500, 6), 안 바닥 z 10, 200 × 150, 긴 쪽 90°, 벽 200 (`positions.json` 없음 → 시험 래퍼에서만 티칭한 것으로 표시)
- 매대: `tools/shelf_real6.json` — 파인애플만 실측(`fixed_shelf.json`), 나머지는 가정 (정면 집기 상품은 윗칸 판 z 228 에 이웃과 30mm 간격, 빼빼로 · 쫄병은 탁자 z 0)
- 순서 `--priority weight`, OpenAI 호출 없음. ROS_DOMAIN_ID 75, LOCALHOST
- 에뮬레이터 TCP = 플랜지 + 200mm (`simtip200`, 에뮬레이터에만 등록)

## 폴더
| 경로 | 내용 |
|---|---|
| `tools/` | 실행 파일 (아래 '다시 돌리기'), 시험 매대 파일, RViz 설정 |
| `results/` | 주문 결과 · 메시 검사 (`rep_NN.json`), 가상 팔 검사 (`v_*.txt`), J6 (`j6_repeat.txt`). `*.pkl`(움직임 기록) · `*.log` 는 git 제외 (`.gitignore`) |
| `proposals/min_pick_z_finger_tip.diff` | MIN_PICK_Z 를 손가락 끝 기준으로 — 제안만, 적용 안 함 |

## 다시 돌리기 (이 노트북 기준 경로)
```bash
T=pickplace_LLM/docs/sim_results_20261201/tools
$T/emu_bringup.sh                       # 터미널 1: 에뮬레이터 bringup (도메인 75, LOCALHOST)
source $T/emu_env.sh                    # 터미널 2: TCP 200 등록 (에뮬레이터에만)
C=/dsr01/dsr_controller2
ros2 service call $C/system/set_robot_mode dsr_msgs2/srv/SetRobotMode "{robot_mode: 0}"
ros2 service call $C/tcp/config_create_tcp dsr_msgs2/srv/ConfigCreateTcp "{name: 'simtip200', pos: [0.0,0.0,200.0,0.0,0.0,0.0]}"
ros2 service call $C/tcp/set_current_tcp dsr_msgs2/srv/SetCurrentTcp "{name: 'simtip200'}"
ros2 service call $C/system/set_robot_mode dsr_msgs2/srv/SetRobotMode "{robot_mode: 1}"
cd $T && BOX="500,6,90,10" python3 -u emu_server_viz.py shelf_real6.json      # 서버 (주문마다 results/emu_rec_NN.pkl)
rviz2 -d $T/emu_view.rviz               # 터미널 3 (source emu_env.sh 후)
$T/send_orders.sh 'cola=1' 'cola=1,cider=1'                                  # 터미널 4: 주문
python3 $T/emu_report.py $T/shelf_real6.json                                 # 메시 검사 (scene_check)
python3 $T/j6_report.py results/emu_rec_*.pkl                                # J6
```
`tools/emu_server_viz.py` 가 이 프로세스 안에서만 바꾸는 것: 상자 자리 · 다시 잡는 곳 티칭 표시, 그리퍼 명령을 에뮬레이터 `gripper_virtual_node` 용 rad 로 변환 (실물 드라이버는 0.1mm 그대로), RViz 그림 (매대 상품 · 쥔 상품 · 놓은 상품), 마커 10Hz, 움직임 기록 20Hz.

## 1. 에뮬레이터 주문 10개 (`results/rep_01`~`10`)
메시 값: 파고듦(음수) 또는 최소 거리 mm. '쥔 상품↔매대 판 0.0'(쥐는 순간 판 위)과 탁자에서 다시 쥐는 순간 0.0 은 뺌.

| # | 주문 | 넣음 / 건너뜀 (이유) | 넣은 순서 | 시간 s | ME | 최대 파고듦 또는 최소 거리 (그 순간) |
|---|---|---|---|---|---|---|
| 1 | cola=1 | cola 1 / — | cola | 116 | 0 | +4.3 손↔매대 상품 (27s 집기) |
| 2 | cola=2 | cola 2 / — | cola, cola | 200 | 0 | +4.3 손↔매대 상품 |
| 3 | cola=1,cider=1 | cola, cider / — | cola, cider | 199 | 0 | +3.2 손↔매대 상품 |
| 4 | cola=1,pineapple=1 | cola, pineapple / — | cola, pineapple | 220 | 0 | **−1.5** 손↔매대 상품 (파인애플 집기, 110 벌림) |
| 5 | cup_ramen=2 | cup_ramen 1 / cup_ramen (봉투 자리 없음) | cup_ramen | 95 | 0 | +9.3 쥔 상품↔상자 벽 |
| 6 | cola=1,cider=1,cup_ramen=1 | cola, cider / cup_ramen (봉투 자리 없음) | cola, cider | 197 | 0 | +3.2 손↔매대 상품 |
| 7 | cola=1,pepero=1,snack_bag=1 | cola, pepero / snack_bag (봉투 자리 없음) | cola, pepero | 163 | 0 | **−16.0** 쥔 빼빼로↔눕힌 콜라 (141s 놓기) |
| 8 | cup_ramen=1,pepero=1,snack_bag=1 | cup_ramen / snack_bag, pepero (봉투 자리 없음) | cup_ramen | 96 | 0 | +9.3 쥔 상품↔상자 벽 |
| 9 | cola=2,cider=1,cup_ramen=1,pepero=1,snack_bag=1 | cola 2, cider, cup_ramen / snack_bag, pepero (봉투 자리 없음) | cola, cola, cider, cup_ramen | 351 | 0 | +3.2 손↔매대 상품 |
| 10 | cola=3 | cola 2 / cola (봉투 자리 없음) | cola, cola | 193 | 0 | +4.3 손↔매대 상품 |

## 2. 데모 후보 3회 반복 (`results/rep_11`~`19`)
| 주문 | 회차 | 넣음 | 상자 안 자리 (x, y, 받침 높이) | 시간 s | ME | 메시 최소 3개 |
|---|---|---|---|---|---|---|
| cola=1,cider=1 | 1 / 2 / 3 | 2/2 · 2/2 · 2/2 | cola (500,−61,0), cider (500,76,0) — 3회 같음 | 200 / 194 / 194 | 0 | 손↔매대 상품 +4.4 / +3.2 / +3.2, 손↔상자 안 상품 +5.8, 손↔상자 벽 +8.0 |
| cola=1,pineapple=1 | 1 / 2 / 3 | 2/2 · 2/2 · 2/2 | cola (500,−61,0), pineapple (465,11,0) — 3회 같음 | 220 / 218 / 219 | 0 | 손↔매대 상품 **−1.4** (3회), 손↔상자 안 상품 +4.2, 쥔 상품↔상자 안 상품 +8.8 |
| cola=2,cider=1,cup_ramen=1 | 1 / 2 / 3 | 4/4 · 4/4 · 4/4 | cola (500,−61,0), cola (500,73,0), cider (500,6,0), cup_ramen (488,−4,66) — 3회 같음 | 351 / 349 / 345 | 0 | 손↔매대 상품 +3.2 / +3.3 / +3.2, 손↔상자 안 상품 +6.9, 쥔 상품↔상자 벽 +9.3 |

(시간은 서버 · 시험 기록 · 같은 PC 의 다른 계산이 함께 돈 값)

## 3. 손목 J6 (에뮬레이터 기록, 0.5초 넘게 멈춘 곳 사이 = 한 번 이동)
| # | 주문 | J6 최소 ~ 최대 (°) | 한 번 이동 최대 회전 | 180° 넘은 이동 |
|---|---|---|---|---|
| 1 | cola=1 | 90 ~ 183 | 91 | — |
| 2 | cola=2 | 83 ~ 183 | 93 | — |
| 3 | cola=1,cider=1 | 90 ~ 183 | 93 | — |
| 4 | cola=1,pineapple=1 | −150 ~ 183 | 181 | 156s 31 → −150 (상자에 놓기) |
| 5 | cup_ramen=2 | 58 ~ 90 | 31 | — |
| 6 | cola=1,cider=1,cup_ramen=1 | 90 ~ 183 | 93 | — |
| 7 | cola=1,pepero=1,snack_bag=1 | −92 ~ 183 | 182 | 152s −92 → 90 (놓은 뒤 대기 자세로) |
| 8 | cup_ramen=1,pepero=1,snack_bag=1 | 58 ~ 90 | 31 | — |
| 9 | 데모 최대 | 58 ~ 183 | 93 | — |
| 10 | cola=3 | 83 ~ 183 | 93 | — |
| 11~19 | 반복 | cola+cider 90~183 · cola+pineapple −150~183 (181°, 3회 모두) · cola2+cider+cup 58~183 | | |

## 4. 위에서 집기 — 손가락 끝 ↔ 받침면 (`tools/pick_only.py`, 메시)
| 경우 | 집는 TCP z (받침면 위) | MIN_PICK_Z 로 잘림 | 손가락 ↔ 받침면 |
|---|---|---|---|
| 빼빼로 세움 75·25·155 (코드 값) | 120 | 아니오 | +90.3 |
| 빼빼로 눕힘 155·75·25 | 2 | 예 | **−8.2** |
| 쫄병 납작 180·130·60 (코드 값) | 25 | 아니오 | +36.0 (폭 130 > 110, 쥘 수 없음) |
| 쫄병 세움 130·60·180 | 145 | 아니오 | +127.2 |

`proposals/min_pick_z_finger_tip.diff` 적용 시 (계산): 빼빼로 눕힘 TCP 2 → 13, 손가락 끝 −8.0 → +3.0. 나머지 셋은 그대로.

## 5. 쥐는 순간 손 ↔ 쥐는 상품 (`tools/grasp_overlap.py`, 메시, 음수 = 손이 상품 안)
| 상품 | 다가갈 때 벌림 | 쥔 폭 |
|---|---|---|
| 콜라 | 82mm: +12.1 | 66mm: +5.7 |
| 사이다 | 76mm: +12.9 | 60mm: +5.8 |
| 컵라면 | 110mm: +3.1 | 98mm: +1.0 |
| 파인애플 | 110mm: +22.0 | 60mm: +5.8 |
| 빼빼로 | 110mm: +10.1 | 25mm: **−12.3** (손가락이 긴 변 75mm 쪽을 가로질러 닫힘) |

## 6. 매대 간격 — 정면 집기에서 손이 이웃과 10mm 이상 (`tools/shelf_gap.py`, 메시, 벌림 폭 코드 값)
필요 간격 = 겉면 ~ 겉면 mm. 이웃 둘 다 집을 수 있으므로 큰 값.

| 이웃 조합 | 필요 간격 | (A 집을 때 / B 집을 때) |
|---|---|---|
| 콜라–콜라 | 34.7 | |
| 콜라–사이다 | 37.5 | 34.5 / 37.5 |
| 콜라–컵라면 | 35.1 | 35.1 / 22.1 |
| 콜라–파인애플 | 41.1 | 34.5 / 41.1 |
| 사이다–사이다 | 37.3 | |
| 사이다–컵라면 | 38.0 | 38.0 / 22.0 |
| 사이다–파인애플 | 40.8 | 37.3 / 40.8 |
| 컵라면–컵라면 | 22.4 | |
| 컵라면–파인애플 | 41.9 | 22.0 / 41.9 |
| 파인애플–파인애플 | 40.8 | |

간격 30mm 일 때 최소 거리: 콜라 +5.6, 사이다 +2.9, 컵라면 +17.8, 파인애플 −1.4 ~ +0.4.

## 7. 빼빼로 놓기 방향 (−16.0mm) — 원인 위치 (고치지 않음)
- `logic/sim_world.py:117-121` `VirtualShelf.grasp()` (고정 매대도 사용): 위에서 집는 자세 `[x, y, z, 0, 180, 0]` 고정 → 손가락이 base x 로 닫힘. `fixed_shelf.py` 는 상품 긴 변을 x 로 봄 → 긴 변을 가로질러 쥠.
- `robot_server.py:167` `held_oriented = not g["front"]` → 짧은 변을 쥐었다고 보고 `pick_place` 가 놓는 방향을 맞춤 → 계획과 90° 어긋남.
- 카메라 경로 `PickPlace._grasp` (`pick_place.py:438-442`) 는 짧은 변 쪽으로 돌리고 `held_oriented=True`.
- 제안: (가) `VirtualShelf.grasp` 위에서 집기 자세를 손가락이 짧은 변을 가로질러 닫히게 돌림 (`turn_to(pose, 90)` 등, 매대 방향이 상품마다 다르면 `fixed_shelf.json` 에 `yaw`) / (나) 고정 매대에서는 `held_oriented=False`.
