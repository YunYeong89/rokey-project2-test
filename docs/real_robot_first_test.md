# 실물 첫 테스트 확인 목록 (pickplace_LLM, 상자 모드)

실제 로봇 노트북에서 **위에서부터 순서대로** 따라 합니다. 한 단계가 실패하면 다음 단계로 넘어가지 않습니다.
기준 코드: `2b02cda` (PR #10, 상자 벽 피하기 · 봉투 인식). 2026-12-01 에 시뮬레이션(가상 팔 · 두산 에뮬레이터)으로만 확인했고, 실제 팔에서는 아직 돌려 보지 않았습니다.

---

## 0. 미리 알아 둘 것 (시뮬레이션에서 확인한 사실)

| 항목 | 내용 |
|---|---|
| 상자 모드 기본값 | `BOX_WALL_HEIGHT = 200` (켜짐), `BASKET_SIZE = (200, 150)`. 끄려면 `PICKPLACE_BOX_WALL=0` |
| config 의 상자 자리 예시값 | `BASKET_CENTER = [53, 605, 0, 0, 180, 0]` (로봇 **+y** 쪽, 예전 비닐봉투 자리). 실제 상자는 로봇 **+x** 쪽이므로 반드시 티칭 (`positions.json`) |
| 티칭 안 하면 | 실제 팔(`dr` 있음)에서는 `use_box_guard()` 가 `상자 자리(봉투 바닥 중심)를 티칭하지 않아 벽을 피할 수 없습니다` 로 **시작을 거부** (에뮬레이터에서 확인) |
| TCP 가 손가락 끝이 아니면 | `TCP 가 플랜지에서 (0, 0, 0)mm — 손가락 끝(앞으로 120~320mm)이어야 ...` 로 **시작을 거부** (에뮬레이터 기본 TCP 에서 확인) |
| 상자 모드에서 넣는 방법 | 위에서 쥔 상품은 수직으로 / 정면으로 쥔 캔 · 컵라면은 **눕혀서**만. 파인애플은 넣는 방법 없음 (정면 집기 + 눕힐 수 없음) → `봉투 자리 없음` 으로 건너뜀 |
| 한 상자에 들어가는 양 | 손이 벽과 8mm 이상 떨어지는 자리가 상자 가운데 부근뿐 → 바닥에는 사실상 **1개**, 나머지는 그 위에 쌓기. 눕힌 캔 위에는 쌓지 않으므로 **캔을 먼저 넣으면 그 뒤 상품은 전부 `봉투 자리 없음`** |
| 실물 코드에 없는 것 | 선반 · 탁자 피하기, 최소 움직임 경로, 콜라 한 줄 굴리기 (`sim/motion_plan.py`, 시뮬레이션 전용). 실물에서 선반 근처는 **티칭한 경유 자세(JREADY 에서 출발)와 approach 방향에 의존** |
| `fixed_shelf.json` (실측) | **파인애플 1칸뿐**. 콜라 등 다른 상품은 `매대에 없음` |

---

## 1. 켜기

모든 터미널: 새 터미널을 열고 `ROS_DOMAIN_ID` 를 확인 (`echo $ROS_DOMAIN_ID`). 시뮬레이션용 도메인(199)과 섞지 않습니다.

### 터미널 1 — 로봇 bringup (real 모드)
```bash
source ~/cobot2_ws/install/setup.bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100            # 카메라 안 씀 (--fixed-shelf)
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 camera:=true  # RealSense 씀 (봉투 인식 · bag_check)
```
- `Configured and activated dsr_controller2` 가 나온 뒤 다음 터미널.
- RViz 는 bringup 이 같이 띄움 (로봇 모델). 상자 · 선반 마커는 실물 모드 서버가 내지 않음.

### 터미널 2 — 점검 (로봇 안 움직임, 3절)
### 터미널 3 — 로봇 서버
```bash
source ~/cobot2_ws/install/setup.bash
cd <저장소>/pickplace_LLM/pickplace_sam3
python3 robot_server.py --gripper ros --fixed-shelf --priority weight --no-bag-detect      # 첫 시험: 카메라 없이, 티칭한 상자 자리
python3 robot_server.py --gripper ros --fixed-shelf --bag-camera --priority weight          # 봉투(상자) 인식까지 (camera:=true, 봉투 촬영 자세 티칭 필요)
```
- ⚠️ 시작하자마자 **대기 자세(JREADY)로 움직입니다**.
- `--priority weight`: LLM 을 부르지 않음 (첫 시험). LLM 은 `LLM_sam3/.env` 의 키가 있을 때 `--priority llm`.
- `내려놓는 곳` 을 티칭하지 않았으면 `--yes` 추가 (웹 주문에는 안 쓰임).
- 준비 완료 로그: `[guard] 상자 벽 검사 켜짐 (안쪽 200x150mm, 벽 높이 200mm, 플랜지~TCP ___mm)` → `로봇 서버 준비 (robot-fixed, 담는 순서 weight) — 주문 대기`

### 터미널 4 — 주문 (웹 대신, 같은 도메인)
```bash
source ~/cobot2_ws/install/setup.bash
cd <저장소>/pickplace_LLM && sed 's/ROS_DOMAIN_ID=199/ROS_DOMAIN_ID='"$ROS_DOMAIN_ID"'/' sim/order.sh > /tmp/order_real.sh
bash /tmp/order_real.sh 'cola=1'
```
(`sim/order.sh` 는 도메인 199 고정 — 실물 도메인으로 바꾼 복사본을 씀. 또는 웹 `pickup_web/web_server.py`)

---

## 2. 티칭할 것 (`teach.py`, 직접교시로 옮기고 Enter)

| 이름 | 하는 법 | 저장 키 | 필수 |
|---|---|---|---|
| 봉투바닥 | 빈 그리퍼, 손가락 닫고 아래로(B=180) → 손가락 끝을 상자 **안 바닥 가운데**에 닿을락 말락 | `basket_center` [x,y,z,A,B,C] | ✅ (없으면 서버 거부) |
| 봉투촬영 | 카메라가 상자 바로 위, 바닥에서 약 **75cm**, 상자 전체가 화면 안 | `basket_view` (joint) | `--bag-camera` · `bag_check --robot` 일 때 |
| 내려놓는곳 | 같은 자세로 탁자 위 빈자리 (상자 · 선반과 떨어진 곳) | `return_spot` | 음성 "빼줘"만 (없으면 `--yes`) |
| basket_yaw | 상자 **긴 쪽(200mm)** 이 base x 축과 이루는 각(°). 긴 쪽이 y 방향이면 `90` | `positions.json` 에 손으로 `"basket_yaw": 90` | 봉투 인식을 끌 때 (`--no-bag-detect`) — `teach.py` 는 이 값을 쓰지 않음 |

```bash
cd <저장소>/pickplace_LLM/pickplace_sam3
python3 teach.py 봉투바닥 내려놓는곳        # 이름 없이 실행하면 upper 부터 물어봄
python3 teach.py 봉투촬영                  # 카메라를 쓸 때
```
- 시뮬레이션은 상자 자리를 `(500, 6)`, 안 바닥 z 10, 긴 쪽 90° 로 가정했습니다 (`sim/check_real.py`, 팀 결정 "로봇에서 50cm").
  이 자리에서 **대기 자세 손 ↔ 벽 27mm** (최소 8mm 필요) — 상자를 이보다 로봇 쪽으로 붙이면 시작을 거부합니다.
- `basket_center` 의 C(rz) 는 손목 카메라 방향에 영향. 시뮬레이션 값: `[500, 6, 10, 0, 180, -90]`.

---

## 3. 실물과 맞춰야 할 값 · 확인 방법

| 값 | 어디 | 확인 방법 |
|---|---|---|
| TCP = RG2 손가락 끝 | 펜던트 TCP 설정 | `box_check.py` (로봇) 출력 `플랜지~TCP ___mm` 가 120~320 안. 시뮬레이션 기준 200 (`config.GRIPPER_LENGTH`). 손가락 끝에 자를 대 펜던트 좌표와 비교 |
| `T_gripper2camera.npy` | `pickplace_sam3/data/` | 봉투 인식 좌표가 맞는지: `bag_check.py --robot` 의 네 귀퉁이 vs 자로 잰 상자 귀퉁이 (±15mm) |
| `JREADY = [0, 0, 90, 0, 90, 90]` | `config.py` 3절 | 펜던트로 이 관절값에 보낸 뒤 손 · 카메라가 상자 · 선반과 떨어져 있는지 눈으로. `box_check.py` 의 `대기 자세에서 손과 벽 ___mm` ≥ 8 |
| 상자 위치 · 방향 | `positions.json` | `box_check.py` 첫 줄 `상자 안쪽 중심 (x, y) ... 긴 쪽 ___°` 가 실물과 같은지 |
| 상자 크기 | `BASKET_SIZE`, `BOX_WALL_HEIGHT`, `BOX_WALL_THICK` | 안쪽 200×150, 높이 200, 벽+비닐 18mm — 자로 |
| 매대 좌표 | `data/fixed_shelf.json` | 펜던트로 상품 앞면 가운데를 쥐어 보고 그 좌표 (지금은 파인애플만) |
| `GRIPPER_CLOSE_AXIS = "x"` | `config.py` | 위에서 집는 상품의 손가락 방향 (README_web_robot.md '알려진 문제') |

---

### 3-1. TCP 정리 (2026-12-01 확인, URDF 메시 · 코드 기준)

| 항목 | 값 |
|---|---|
| 코드가 가정하는 TCP | 플랜지에서 도구 z 로 **200mm** (`config.GRIPPER_LENGTH`). 가상 팔(`sim_arm.fk`), 손 모양 표(`data/hand_profile.json`, `sim/make_hand_profile.py` 가 TCP 200 기준으로 만듦), 에뮬레이터 시험 TCP 모두 200 |
| 상자 벽 검사(`box_walls.BoxGuard`) | 컨트롤러 TCP 길이를 읽어(`tool_length`) 120~320mm 면 통과시키고, **그 길이 끝에 TCP 200 기준 손 모양 표를 붙임** → 실제 TCP 가 200 이 아니면 그 차이만큼 손 위치를 틀리게 봄. `TIP = 11` (손가락 끝이 TCP 보다 더 나온 길이, 주석: "실제 TCP 는 손가락 끝이라 여유가 됨") |
| RG2 손가락 끝 (URDF 메시, TCP 200 대비 도구 z) | 벌림 110mm: −11 · 82mm: +6 · 66mm: +15 · 40mm: +26 · 0mm(닫힘): +33 — 닫을수록 앞으로 나옴. 손가락 패드 범위 (66mm): −42 ~ +15 |
| 정면 집기 | TCP 를 상품 중심(캔 정중앙)에 둠 → TCP 200 이면 패드(−42 ~ +15)가 캔 중심을 감쌈 |
| README_web_robot.md | "TCP 가 RG2 손가락 끝" — 손가락 끝은 폭에 따라 플랜지 + 189 ~ 233mm 라 한 값이 아님 |

펜던트에서 확인할 값
1. 지금 설정된 TCP 이름 · 값 (x, y, z, rx, ry, rz). `box_check.py` 출력 `플랜지~TCP ___mm` 와 같은지.
2. TCP z 가 **200** 인지 (코드 · 손 모양 표가 가정하는 값). 다르면 → 200 으로 맞추거나 팀원과 상의해 `GRIPPER_LENGTH` · `hand_profile.json` 을 그 값으로 다시 만들기 (`sim/make_hand_profile.py`).
3. TCP x, y 가 0 인지 (`tool_length` 는 20mm 까지 어긋나도 통과시킴).
4. 실물로: 그리퍼를 다 벌린(110) 상태와 닫은 상태에서 손가락 끝을 자로 재서 플랜지 + 189 / + 233 (URDF) 과 비교. RG2 장착 부품(퀵체인저 등)이 URDF 와 다르면 이 값이 달라짐.

## 4. 안전 순서

시작 전: **비상정지 담당 1명** (펜던트를 손에 들고, 다른 일 하지 않기). 로봇 반경 안에 사람 없음.

| # | 단계 | 통과 기준 | 실패하면 볼 것 |
|---|---|---|---|
| 1 | 펜던트 속도 낮추기 (협동 속도 / 오버라이드 20~30%) | — | — |
| 2 | `python3 box_check.py` (로봇 bringup 필요, **움직이지 않음**) | `[guard] 상자 벽 검사 켜짐`, `플랜지~TCP` 120~320, 대기 자세 여유 ≥ 8mm, 주문할 상품이 `○` | `✗ TCP 가 플랜지에서 ...` → 펜던트 TCP / `상자 자리 ... 티칭하지 않아` → teach.py 봉투바닥 / `대기 자세에서 ... 너무 가깝` → 상자를 멀리 |
| 3 | 팔을 봉투 촬영 자세로(펜던트) → `python3 bag_check.py --robot` (**움직이지 않음**) | 네 귀퉁이가 실제 상자와 ±15mm, `data/last_bag.jpg` 에 초록 직사각형이 상자 안쪽에 | `data/last_bag.jpg` (파랑 테두리 · 빨강 점 · 초록 20×15), 오류 문구 (`봉투를 찾지 못했습니다`, 넓이 · 깊이 비율) |
| 4 | **상자 없이** 1회: 상자를 치우고 `cola=1` (`--no-bag-detect`) | 집기 → 상자 자리 위 벽 높이로 이동 → 수직으로 내려가 놓음 → 대기 자세 | 터미널 3 로그의 `🛑`, `[guard]`, `MotionError` 문구. 손 높이가 벽 위(z ≈ 바닥+220 이상)로 지나가는지 눈으로 |
| 5 | **상자 놓고** 1회: 같은 `cola=1` | 콜라가 상자 바닥에 눕혀짐, 손 · 카메라가 벽에 안 닿음 | `data/last_basket.png` (봉투 지도 — 카메라가 있을 때), `[basket] 상품 자리`, `벽까지 손 ___mm` |
| 6 | 콜라 1개 → 2개 (`cola=2`) | 시뮬레이션 결과: 둘째 콜라는 `봉투 자리 없음` 으로 건너뜀 (눕힌 캔 위에 안 쌓음) — 그대로면 정상 | 웹 · 터미널 4 의 `skipped` |
| 7 | 데모 조합 (5절) | 표의 예상과 같음 | 같은 로그 |

각 단계 사이에 로봇 서버를 다시 켜면 봉투 기록이 비워집니다 (웹 주문은 주문마다 새 봉투로 봄 — **상자를 비우고** 다음 주문).

### 놓기 실패 (`PlaceFailed`)
- 로그 `🛑 {상품}: 놓기 동작 실패 — ...` → 그리퍼는 **열지 않고** 위로 올려 대기 자세. 웹 `놓기 실패 — 로봇이 ...을(를) 쥐고 ...`
- 직원이 상품을 받친 뒤 그리퍼 열기 → robot_server 재시작 (README_web_robot.md 4절 명령)

---

## 5. 데모 조합 (상자 모드, 시뮬레이션 기준)

넣는 순서(`--priority weight`)는 무거운 것부터라 **콜라(370g)가 먼저** → 그 뒤 상품은 자리가 없음.

| 조합 | 시뮬레이션 결과 (`sim/check_real.py`, 상자 (500, 6)) |
|---|---|
| `cola=1` | 1/1 |
| `cider=1`, `cup_ramen=1` | 각 1/1 (눕혀서) |
| `spam_can=1,soap_box=1,mini_tissue=1` | 3/3 (스팸 바닥 → 비누 → 티슈 쌓기) |
| `tuna_can=1,soap_box=1,mini_tissue=1` | 3/3 |
| `spam_can=1,soap_box=1,pepero=1` | 3/3 |
| `spam_can=1,tuna_can=1` | 2/2 |
| `cola=1,soap_box=1,mini_tissue=1` | 1/3 (콜라만) |
| `cola=2` | 1/2 |

⚠️ 위에서 집는 상품(스팸 · 참치 · 비누 · 티슈 · 빼빼로)은 `fixed_shelf.json` 에 좌표가 없고, 위에서 집는 손가락 방향 문제가 남아 있습니다 (README_web_robot.md). 실물 첫 데모는 **콜라 1개** 또는 **컵라면 1개**가 현재 코드로 가능한 범위입니다 (매대 좌표를 재서 `fixed_shelf.json` 에 넣은 뒤).

---

## 6. 끝내기
터미널 4 → 3(robot_server, Ctrl+C) → 1(bringup) 순서. 그리퍼에 상품이 있으면 먼저 받기.
