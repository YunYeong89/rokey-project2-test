# 웹 주문 → 담는 순서(LLM) → 잡기 키워드 (feature/order-keywords)

웹에서 **주문하기**를 누르면 웹이 담는 순서를 정하고(LLM, 안 되면 무게 순서), 그 순서를 **잡기 키워드 리스트**로 바꿔
① ROS 토픽 `/order` (로봇 서버용) 와 ② ROS2 서비스 `/pick_keywords_srv` (팀원 잡기 코드용) 로 보냅니다.

> ⚠️ **실제 팔에서는 아직 돌려 보지 않았습니다.** 확인은 가상 팔 · 두산 에뮬레이터 · 가짜 서비스 서버로만 했습니다.
> 실제 팔로 시험할 때는 [docs/real_robot_first_test.md](docs/real_robot_first_test.md) 의 안전 순서를 먼저 보세요.

---

## 목차
1. [전체 흐름](#1-전체-흐름)
2. [처음 한 번 준비](#2-처음-한-번-준비)
3. [터미널 공통 설정](#3-터미널-공통-설정)
4. [실행 방법](#4-실행-방법) — 연결 테스트 / 팀원 잡기 코드와 연결 / 웹 없이 / 계획만 확인 / 실제 팔
5. [잡기 서비스 받기 (팀원용)](#5-잡기-서비스-받기-팀원용)
6. [주고받는 데이터](#6-주고받는-데이터)
7. [LLM 담는 순서](#7-llm-담는-순서)
8. [설정값 (환경 변수 · 옵션)](#8-설정값-환경-변수--옵션)
9. [문제 해결](#9-문제-해결)
10. [테스트](#10-테스트)
11. [이 브랜치에 들어 있는 것](#11-이-브랜치에-들어-있는-것)

---

## 1. 전체 흐름

```
 손님 화면 (pickup_web, web_server.py)
   │  주문하기  → 바로 "재고 확인 중" 창
   │
   ├─ 웹 계획 (pickup/planner.py) ── 담는 순서: LLM (packing_planner, 10초) / 실패 · 키 없음 → 무게 순서
   │     결과 plan = {keywords, sequence_ids, names_ko, source, skipped, reasons, pack_ids}  → 주문 기록에 저장
   │
   ├─▶ ROS 토픽  /order  {order_id, items, source, stock, plan}
   │       └─▶ robot_server.py  (--keywords-only: 팔 없이 / 옵션 없음: 우리 집기 · 포장)
   │              ├─▶ /pick_keywords 토픽 · data/last_keywords.json (같은 키워드)
   │              └─▶ /order_status ──▶ 웹 화면 (재고 확인 중 → 완료 → 수령 대기)
   │
   └─▶ ROS2 서비스  /pick_keywords_srv  (rokey_interfaces/srv/PickKeywords)
           요청 {keywords: ['coke','coke','cupnoodle'], order_id: 7}
           └─▶ 팀원 잡기 코드 (지금은 가짜 서버 tools/keywords_service_dummy.py)
                응답 {success, message} → 주문 기록 keywords_call · 직원 화면
```

- 키워드 이름은 `pickplace_LLM/pickplace_sam3/data/vision_labels.json` 한 곳에서 관리합니다 (웹 · 로봇이 같은 파일을 읽음).
- 키워드 표에 없는 상품(파인애플 · 스팸 등)은 오류가 아니라 `keywords` 에서 빠지고 `skipped` 에 들어갑니다.
- **웹 화면의 주문 진행은 로봇 서버가 보내는 `/order_status` 로만 바뀝니다.** 로봇 서버를 켜지 않으면 키워드는 팀원 코드로 가지만 웹 주문은 "재고 확인 중"에 멈춥니다 → 연결 테스트 때는 `robot_server.py --keywords-only` 를 같이 켜세요.

---

## 2. 처음 한 번 준비

### 2-1. 코드 받기
```bash
cd ~/Desktop/cobot2/rokey-b3-project2            # 각자 저장소 폴더
git fetch origin
git checkout -b feature/order-keywords origin/feature/order-keywords
# 이미 받았으면: git checkout feature/order-keywords && git pull origin feature/order-keywords
```

### 2-2. ROS 2 · 파이썬
- Ubuntu + ROS 2 Jazzy (`/opt/ros/jazzy`), 시스템 파이썬 `/usr/bin/python3`
- 웹: `fastapi uvicorn "qrcode[pil]"` (자세히: [pickplace_LLM/README_web_robot.md](pickplace_LLM/README_web_robot.md) 1-2절 — venv 는 `--system-site-packages`)
- 웹 계획은 로봇 쪽 코드(`pickplace_sam3/logic/order_keywords.py`)를 불러오므로 **numpy · scipy · opencv** 가 필요 (로봇 PC 시스템 파이썬에는 이미 있음. 다른 PC 면 `pip install numpy scipy opencv-python`)
- LLM: `pip install openai` (없으면 무게 순서로만)

### 2-3. 잡기 서비스 인터페이스 빌드 (웹 · 팀원 잡기 코드가 도는 PC 마다 한 번, srv 를 바꾸면 다시)
```bash
cd ~/Desktop/cobot2/rokey-b3-project2/ros_pkgs
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rokey_interfaces
# → ros_pkgs/install/ 생김 (git 에는 안 올라감)
```

### 2-4. (선택) OpenAI 키 — 웹 LLM 담는 순서
```bash
cd ~/Desktop/cobot2/rokey-b3-project2/pickplace_LLM/LLM_sam3
cp .env.example .env
nano .env                    # OPENAI_API_KEY=sk-... (이 파일은 .gitignore — git 에 절대 올리지 않기)
```
키가 없으면 LLM 을 부르지 않고 바로 무게 순서로 합니다.

### 2-5. (선택) https 인증서 — `web_server.py --https`
태블릿 · 휴대폰에서 카메라(QR)를 쓰려면 https 가 필요합니다. `pickup_web/` 에 `cert.pem` · `key.pem` (mkcert, [pickup_web/README.md](pickup_web/README.md) "--https" 절). 이 PC 브라우저만 쓰면 `--https` 없이도 됩니다.

---

## 3. 터미널 공통 설정
**새 터미널마다** 저장소 폴더에서:
```bash
cd ~/Desktop/cobot2/rokey-b3-project2
source /opt/ros/jazzy/setup.bash
source ros_pkgs/install/setup.bash      # 잡기 서비스 타입 (안 하면 웹이 서비스를 안 부름 · 가짜 서버가 안 켜짐)
export ROS_DOMAIN_ID=70                 # 웹 · 로봇 서버 · 잡기 코드 모두 같은 번호 (팀은 70번대)
```
- 같은 와이파이 · 같은 `ROS_DOMAIN_ID` 에서 누군가 **옵션 없는** `robot_server.py` 를 켜 두면 여러분의 주문으로 **팔이 움직일 수 있습니다**. 시험 전에 확인하세요.
- 이 PC 안에서만 시험하려면 `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (다른 PC 와 안 섞임).

---

## 4. 실행 방법

### 4-1. 연결 테스트 — 팔 없이 (가짜 잡기 서버)
터미널 3개, 모두 [3. 공통 설정](#3-터미널-공통-설정) 을 먼저.

| 터미널 | 명령 | 확인 |
|---|---|---|
| 1 가짜 잡기 서버 | `python3 pickplace_LLM/pickplace_sam3/tools/keywords_service_dummy.py` | `[dummy] /pick_keywords_srv ... 기다리는 중` |
| 2 웹 | `cd pickup_web && python3 web_server.py --https` | `[web] 잡기 키워드 서비스: /pick_keywords_srv ...` + `[web] ROS2 로봇 모드` |
| 3 로봇 서버 (키워드만) | `cd pickplace_LLM/pickplace_sam3 && python3 robot_server.py --keywords-only --priority weight` | `로봇 서버 준비 (keywords-only, ...) — 주문 대기` |

웹(손님 화면)에서 콜라 2 · 컵라면 1 주문하기 →
- 바로 "재고 확인 중" 창 → LLM 이면 몇 초 뒤 → "수령 대기"
- 터미널 1: `[dummy] 주문 N: ['coke', 'coke', 'cupnoodle']`
- 터미널 2: `[web] 담는 순서: 콜라(coke) → 콜라(coke) → 컵라면(cupnoodle) [llm, 웹 계획] (6.5s)` · `[web] ✅ 주문 N 잡기 키워드 [...] → ok: 3개 받음`
- 터미널 3: `담는 순서: ... [llm, 웹 계획]`
- 직원 화면(관리자 로그인) 픽업 표에서 "담는 순서"를 펼치면 순서 · source · 이유 · 잡기 서비스 결과

`--keywords-only` 는 팔 · 그리퍼 · 카메라를 **만들지 않습니다** (키워드를 내보내고 웹에 "완료"만 돌려줌).

### 4-2. 팀원 잡기 코드와 연결
4-1 에서 터미널 1 (가짜 서버) 대신 **팀원 서버**를 켭니다 ([5. 잡기 서비스 받기](#5-잡기-서비스-받기-팀원용)). 나머지는 같습니다.
- 팀원 서버가 **다 잡은 뒤 응답**하면 웹의 응답 대기 시간을 늘립니다: 웹을 켜기 전에 `export PICKUP_KEYWORDS_TIMEOUT=120`
- 팀원 srv 이름 · 타입 · 필드가 다르면 [8. 설정값](#8-설정값-환경-변수--옵션) 의 `PICKUP_KEYWORDS_*` 로 바꿉니다 (코드 수정 없이).

### 4-3. 웹 없이 시험
```bash
cd pickplace_LLM/pickplace_sam3
python3 tools/send_order.py cola=2 cup_ramen=1              # /order 를 무게 순서 plan 과 함께 (LLM 안 씀)
python3 tools/send_order.py --keywords coke,coke,cupnoodle  # 키워드 그대로
python3 tools/send_order.py cola=1 --no-plan                # plan 없이 (로봇 서버가 스스로 정함)
python3 tools/order_listener.py                             # /order 를 받아 키워드만 출력 (토픽으로 받는 예시)
ros2 service call /pick_keywords_srv rokey_interfaces/srv/PickKeywords "{keywords: ['coke','coke'], order_id: 1}"
```
`send_order.py` 는 `/order` 토픽만 보냅니다 (잡기 서비스는 웹만 부름). 서비스는 `ros2 service call` 로 직접 시험하세요.

### 4-4. 담는 순서 계획만 확인 (ROS · 웹 서버 없이)
```bash
python3 pickup_web/plan_check.py cola=2 cup_ramen=1 pepsi=1                    # 웹 계획 (키가 있으면 실제 LLM 1번 호출)
python3 pickup_web/plan_check.py cola=2 cup_ramen=1 --priority weight          # 무게 순서만
python3 pickplace_LLM/pickplace_sam3/keywords_check.py cola=2 cup_ramen=1 --priority weight   # 로봇 쪽 같은 함수
```

### 4-5. (참고) 실제 팔까지 — 아직 실물에서 검증 안 됨
```bash
# 터미널 A: 로봇 bringup (real)
source ~/cobot2_ws/install/setup.bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100
# 터미널 B: 로봇 서버 — --keywords-only 없이 (팔이 움직임!), 고정 매대 좌표
cd pickplace_LLM/pickplace_sam3 && python3 robot_server.py --gripper ros --fixed-shelf --priority weight
```
- 웹이 보낸 `plan` 이 있으면 그 순서대로 집고 포장합니다 (LLM 을 다시 부르지 않음).
- 이 브랜치에는 **상자에 캔 밀기 · 탁자에서 다시 잡기 · J6 보정**도 들어 있습니다 (시뮬레이션에서만 확인). 첫 시험은 반드시 [docs/real_robot_first_test.md](docs/real_robot_first_test.md) 순서대로 (펜던트 속도 낮추기, 비상정지 담당, 티칭).
- 지금은 웹이 잡기 서비스(팀원 코드)와 로봇 서버(우리 집기)에 **둘 다** 보냅니다. 팀원 코드가 잡고 우리가 포장하는 연결은 아직 없습니다 (`robot_server.py` 의 `pick_one` 자리).

---

## 5. 잡기 서비스 받기 (팀원용)

| 항목 | 값 |
|---|---|
| 서비스 이름 | `/pick_keywords_srv` |
| 타입 | `rokey_interfaces/srv/PickKeywords` (저장소 `ros_pkgs/rokey_interfaces/`) |
| 부르는 쪽 | 웹 (`web_server.py`, `--mock` · `--demo` 가 아닐 때), 주문마다 1번 (`/order` 발행 직후) |
| 언제 | 웹이 담는 순서를 정한 뒤 (LLM 이면 주문 후 몇 초) |

`ros_pkgs/rokey_interfaces/srv/PickKeywords.srv`
```
string[] keywords     # 집을 순서대로, 같은 상품은 개수만큼 (예: ['coke', 'coke', 'cupnoodle'])
int32 order_id
---
bool success
string message
```

### 5-1. 서버 쪽 코드 (파이썬)
```python
import rclpy
from rokey_interfaces.srv import PickKeywords

def handle(req, res):
    for kw in req.keywords:          # 집을 순서대로 — 여기서 잡기 코드 (예: pick(kw))
        print(req.order_id, kw)
    res.success = True
    res.message = f"{len(req.keywords)}개 받음"
    return res

rclpy.init()
node = rclpy.create_node("pick_keywords_server")
node.create_service(PickKeywords, "/pick_keywords_srv", handle)
rclpy.spin(node)
```
전체 예시: `pickplace_LLM/pickplace_sam3/tools/keywords_service_dummy.py` (`--delay 초` 늦게 답하기 · `--fail` 실패로 답하기).

실행 전에 **그 터미널에서** `source ros_pkgs/install/setup.bash` (없으면 `ModuleNotFoundError: No module named 'rokey_interfaces'`).
팀원 패키지에서 쓰려면 `package.xml` 에 `<depend>rokey_interfaces</depend>` 를 넣고, 같은 워크스페이스에 `ros_pkgs/rokey_interfaces` 를 두거나 이 저장소의 `ros_pkgs/install/setup.bash` 를 먼저 source 합니다.

### 5-2. 응답과 웹의 처리
| 경우 | 웹이 하는 일 (주문은 항상 그대로 진행) |
|---|---|
| `success=True` | 로그 `✅ ... → ok`, 주문 기록 `keywords_call.status = ok` |
| `success=False` | `failed` 로 기록 + 직원 화면 알림 (message 포함) |
| 서비스가 없음 | 1초 뒤 1번 더 보고, 그래도 없으면 `no_service` + 경고 로그 + 직원 알림 "잡기 서비스 연결 안 됨" |
| 응답이 5초 넘게 없음 | `timeout` "응답 없음" 기록만 (서버는 계속 일해도 됨). 다 잡은 뒤 응답하는 방식이면 `PICKUP_KEYWORDS_TIMEOUT` 을 늘리기 |
| 웹에 `rokey_interfaces` 가 없음 | 웹은 그대로 켜지고 경고 한 줄 — 서비스를 안 부름 |
| 보낼 키워드가 없음 (표에 없는 상품만 주문) | 서비스를 부르지 않음 |

웹은 `call_async` 로 부르므로 서버가 오래 걸려도 웹 화면은 멈추지 않습니다.

### 5-3. 키워드 표 (`pickplace_LLM/pickplace_sam3/data/vision_labels.json`)
| 우리 상품 id | 이름 | 키워드 |
|---|---|---|
| cola | 콜라 | coke |
| cider | 사이다 | sprite |
| pepsi | 펩시 | pepsi |
| cup_ramen | 컵라면 | cupnoodle |
| pepero | 빼빼로 | pepero |
| snack_bag | 과자(쫄병) | bag_snack |

팀원 코드가 다른 이름을 쓰거나 상품을 늘리려면 이 파일만 고치고 웹 · 로봇 서버를 다시 켭니다 (예: `"spam_can": "spam"`). 같은 키워드를 두 상품에 쓰면 오류로 막습니다.

---

## 6. 주고받는 데이터

### `/order` (std_msgs/String, JSON) — 웹 → 로봇 서버
```json
{"order_id": 7, "items": {"cola": 2, "cup_ramen": 1, "water": 1}, "source": "web", "stock": {"cola": 3, "cup_ramen": 3},
 "plan": {"keywords": ["coke", "coke", "cupnoodle"], "sequence_ids": ["cola", "cola", "cup_ramen"],
          "names_ko": ["콜라", "콜라", "컵라면"], "source": "llm", "skipped": [], "reasons": [...],
          "pack_ids": ["cola", "cola", "cup_ramen"], "origin": "web", "seconds": 6.46}}
```
- `plan` 은 새로 더한 필드 — 나머지는 예전 그대로. 계획을 끄면(`PICKUP_PLAN_PRIORITY=off`) `plan` 없이 예전 모양.
- `items` 의 `water` 처럼 로봇 상품이 아닌 것(직원 준비)은 `plan` 에 넣지 않음.

| plan 필드 | 뜻 |
|---|---|
| `keywords` | 팀원 잡기 코드 이름, 집을 순서대로 (같은 상품은 개수만큼) |
| `sequence_ids` | 우리 상품 id (`keywords` 와 같은 순서 · 길이) |
| `names_ko` | 한국어 이름 |
| `source` | `llm` 또는 `weight` (LLM 실패 · 키 없음 · 10초 넘음 · 규칙 위반) |
| `skipped` | 키워드 표에 없어 뺀 상품 `[{id, count, name, reason}]` |
| `reasons` | `llm` 일 때 단계별 이유 `[{id, name, keyword, reason}]` |
| `pack_ids` | 키워드 없는 상품까지 넣은 전체 담는 순서 (우리 포장용) |
| `llm_error` | (있으면) 무게 순서로 바꾼 이유 |

### `/pick_keywords` (std_msgs/String, JSON) · `data/last_keywords.json` — 로봇 서버
순서를 정한 직후 같은 내용 (`plan` + `order_id`, 웹 계획이면 `origin: "web"`, 재고 부족으로 개수가 바뀌었으면 `adjusted: true`). 자세히: [docs/pick_keywords.md](docs/pick_keywords.md)

### 주문 기록 (`pickup_web/data/runtime/orders.json`)
주문마다 `plan` 과 `keywords_call` ({status, message, keywords, service, seconds}) 이 저장됩니다. 테스트 주문도 실제 기록에 남으니 관리자 화면에서 정리하세요.

---

## 7. LLM 담는 순서
- 지시문: `pickplace_LLM/packing_planner/prompts/system_ko.txt` (코드 수정 없이 이 파일만 고치면 됨)
  - 지금: 짧은 목표형 ("먼저 담는 상품이 아래 ... 눌리거나 깨지지 않고 봉투가 안정적이도록")
  - 이전 규칙 8개 버전: `prompts/system_ko_rules8.txt` — 되돌리기: `cp prompts/system_ko_rules8.txt prompts/system_ko.txt`
- LLM 에 주는 것: 주문 상품만의 무게 · 크기 · fragile · 담기 속성(`top_only` · `stack_on_top` · `upright_only` …), 봉투 바닥 200 × 150 · 평소 150 · 최대 200
- 모델 `gpt-4o`, temperature 0, JSON 스키마 강제, 웹에서 10초 제한
- **무게 순서로 바꾸는 경우**: 키 없음(바로) · 10초 넘음 · API 오류 · 개수가 주문과 다름 · 맨 위 전용(`top_only`: 컵라면 · 과자 · 계란)이 다른 상품보다 앞
  - 무게 순서 = 무거운 → 큰 → 가볍고 작은, 맨 위 전용은 맨 뒤
- 확인: 웹 로그 `[llm, 웹 계획] (6.5s)` / `[weight, 웹 계획] (0.0s)`, 직원 화면 "담는 순서", 주문 기록 `plan.llm_error`, 호출 기록 `pickplace_LLM/packing_planner/data/plan_log.jsonl`
- 주문 버튼은 계획을 기다리지 않습니다 — 누르자마자 "재고 확인 중"(메시지 "담는 순서를 정하고 있어요"), 계획이 끝나면 `/order` · 잡기 서비스. 계획하는 동안 다른 주문은 "다른 주문을 처리 중"으로 막힙니다.

---

## 8. 설정값 (환경 변수 · 옵션)

### 웹 (`web_server.py` 를 켜기 전에 `export`)
| 변수 | 기본 | 뜻 |
|---|---|---|
| `PICKUP_PLAN_PRIORITY` | `llm` | `llm` / `weight` (키가 있어도 무게 순서) / `off` (plan 없이 `/order` — 로봇 서버가 정함) |
| `PICKUP_PLAN_TIMEOUT` | `10` | LLM 응답 시간 제한(초) |
| `PICKUP_PLAN_ASYNC` | `1` | `0` 이면 주문 응답 전에 계획 (테스트용) |
| `PICKUP_KEYWORDS_SERVICE` | `/pick_keywords_srv` | 잡기 서비스 이름. `off` 면 부르지 않음 |
| `PICKUP_KEYWORDS_SRV_TYPE` | `rokey_interfaces/srv/PickKeywords` | 타입 `패키지/srv/이름` |
| `PICKUP_KEYWORDS_FIELD` | `keywords` | 요청의 키워드 필드 |
| `PICKUP_KEYWORDS_ID_FIELD` | `order_id` | 요청의 주문 번호 필드 (비우면 안 넣음) |
| `PICKUP_KEYWORDS_TIMEOUT` | `5` | 응답 기다리는 시간(초) |
| `PICKUP_KEYWORDS_RETRY_SEC` | `1` | 서비스가 없을 때 다시 볼 때까지(초, 1번) |
| `PICKPLACE_DIR` | `<저장소>/pickplace_LLM/pickplace_sam3` | 웹이 불러오는 로봇 쪽 코드 폴더 |

웹 실행 옵션: `--https` (인증서), `--port 8000`, `--mock` · `--demo` (로봇 없이 — 잡기 서비스를 부르지 않음)

### 로봇 서버 (`robot_server.py`)
| 옵션 | 뜻 |
|---|---|
| `--keywords-only` | 팔 · 카메라 없이 키워드만 (`/pick_keywords` · `last_keywords.json`), 웹에 "완료" |
| `--priority weight` / `llm` / `near_heavy` | `/order` 에 `plan` 이 **없을 때** 스스로 정하는 방법 (`plan` 이 있으면 무시하고 그 순서) |
| `--fixed-shelf` · `--gripper ros` · `--sim` | 기존과 같음 ([pickplace_LLM/README_web_robot.md](pickplace_LLM/README_web_robot.md)) |

---

## 9. 문제 해결
| 증상 | 원인 · 해결 |
|---|---|
| 웹 주문이 "재고 확인 중" 에서 안 넘어감 | 로봇 서버가 없음 → `robot_server.py --keywords-only` 를 켜고 다시 주문. 이미 멈춘 주문은 웹 재시작(진행 중 주문은 "서버가 다시 켜져서 중단"으로 정리) 또는 `ros2 topic pub --once /order_status std_msgs/msg/String "{data: '{\"order_id\": 5, \"state\": \"cancelled\", \"message\": \"테스트 정리\"}'}"` |
| "로봇이 다른 주문을 처리 중이에요" | 이전 주문이 아직 진행 중(위와 같음) 또는 LLM 계획 중(몇 초 기다리기) |
| 가짜 서버 · 웹: `No module named 'rokey_interfaces'` / `... 불러오지 못해 서비스 호출을 끕니다` | 그 터미널에서 `source ros_pkgs/install/setup.bash` 안 함 (없으면 [2-3 빌드](#2-3-잡기-서비스-인터페이스-빌드-웹--팀원-잡기-코드가-도는-pc-마다-한-번-srv-를-바꾸면-다시)) |
| 가짜 서버가 "기다리는 중" 에서 그대로 | 정상 — 요청을 기다리는 중. 웹 주문 또는 `ros2 service call` |
| 웹 로그 `→ no_service` · 직원 알림 "잡기 서비스 연결 안 됨" | 서버가 안 켜짐 · `ROS_DOMAIN_ID` 가 다름 · 서비스 이름이 다름 |
| 웹 시작 로그 `ROS2 연결 실패 → 데모 모드` | 웹 터미널에서 `source /opt/ros/jazzy/setup.bash` 안 함 (데모 모드는 서비스를 안 부름) |
| 주문한 상품 일부만 키워드로 감 (예: 스팸) | 키워드 표에 없는 상품 → `skipped` ([5-3](#5-3-키워드-표-pickplace_llmpickplace_sam3datavision_labelsjson)) |
| LLM 인데 너무 빠름 · `[weight, 웹 계획] (0.0s)` | 키 없음 → `plan.llm_error` 확인, [2-4](#2-4-선택-openai-키--웹-llm-담는-순서) |
| `--https` 로 켜자마자 끝남 | `pickup_web/cert.pem` · `key.pem` 없음 — 출력된 mkcert 명령 실행 |
| 화면이 예전 그대로 | 브라우저 강력 새로고침 (예전 JS 캐시) |

---

## 10. 테스트
실제 OpenAI · 실제 팔 없이 (가짜 LLM · 가짜 서비스 클라이언트):
```bash
cd pickup_web && python3 -m pytest tests -q                                  # 웹 (계획 · 잡기 서비스 포함)
cd pickplace_LLM && python3 -m pytest packing_planner/tests -q                # LLM 순서 · 무게 순서
cd pickplace_LLM/pickplace_sam3 && python3 -m pytest tests -q                 # 로봇 (상자 벽 테스트가 길어 약 15분)
cd pickplace_LLM/pickplace_sam3 && python3 -m pytest tests/test_order_keywords.py -q   # 키워드 · 웹 계획 → 로봇만
```
웹 테스트는 `tests/conftest.py` 가 계획을 무게 순서로 고정합니다 (키가 있어도 API 를 부르지 않음).

---

## 11. 이 브랜치에 들어 있는 것
`origin/main` 위 (PR #10 `2b02cda` 기준) 커밋:

| 커밋 | 내용 |
|---|---|
| `7ea3f2a` | 상자에 캔 밀기 · 탁자에서 다시 잡기 · J6 보정 · 새 봉투 마커 (시뮬레이션에서만 확인) |
| `2c245e9` · `a9269db` · `ca922f8` | 실물 첫 테스트 문서 (TCP), 시뮬레이션 결과 보관 `pickplace_LLM/docs/sim_results_20261201/` |
| `c787a1b` | 웹 계획 → 담는 순서 · 잡기 키워드 (`/pick_keywords`, `vision_labels.json`), 펩시 상품, `--keywords-only`, 상품 루프 `pick_one → pack_one` |
| `6eee0fd` · `06e0bd5` | 연결 테스트 도구 `tools/send_order.py` · `tools/order_listener.py`, 문서 |
| `69e252e` | 잡기 키워드 ROS2 서비스 (`ros_pkgs/rokey_interfaces`, 웹 `keywords_service.py`, 가짜 서버) |
| `ba873be` | 주문하기 → 바로 "재고 확인 중" (계획은 응답 뒤에) |
| `6c96f85` | LLM 프롬프트를 짧은 목표형으로 (이전 것은 `system_ko_rules8.txt`) |

**아직 안 된 것 · 확인할 것**
- 실제 팔에서 한 번도 안 돌림 (밀기 · 다시 잡기 포함)
- 팀원 srv 이름 · 타입이 정해지면 기본값 변경 (지금은 환경 변수로 바꿀 수 있음)
- 펩시: 인식 프롬프트(`DINO_PROMPTS` 의 콜라에 "black pepsi can")와 음성 주문(`LLM_sam3` "콜라 = 코카콜라 + 펩시")에서는 아직 콜라로 감. 크기 · 무게는 콜라 캔과 같은 임시값 (실측 필요)
- `origin/main` 과 합칠 때 `pickup_web/data/products.json` 한 곳 충돌 (main 의 `lgbm_proxy` 와 펩시 줄) — 둘 다 남기면 됨
- 웹 계획이 로봇 쪽 코드를 import (numpy 필요) — 계획 · 포장 코드 완전 분리는 따로 진행 예정

관련 문서: [docs/pick_keywords.md](docs/pick_keywords.md) (키워드 형식 상세) · [docs/real_robot_first_test.md](docs/real_robot_first_test.md) (실물 첫 테스트) · [docs/real_sim_fixes.md](docs/real_sim_fixes.md) (밀기 · 다시 잡기 요약) · [pickplace_LLM/README_web_robot.md](pickplace_LLM/README_web_robot.md) (웹 → 실제 로봇 기존 안내)
