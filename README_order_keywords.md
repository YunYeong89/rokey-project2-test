# 웹 주문 → 담는 순서(LLM) → 잡기 키워드

웹에서 **주문하기**를 누르면 웹이 담는 순서를 정하고(LLM, 안 되면 무게 순서),
잡기 키워드 리스트를 ROS2 서비스 `/pick_keywords_srv` 로 팀원 잡기 코드에 보냅니다.

```
웹 주문하기 → 담는 순서 (LLM / 무게 순서)
   ├─▶ 서비스 /pick_keywords_srv  {keywords: ['coke','coke','cupnoodle'], order_id}  → 팀원 잡기 코드
   └─▶ 토픽 /order (+ plan)  → robot_server.py → /order_status → 웹 화면 (재고 확인 중 → 수령 대기)
```

## 1. 처음 한 번 — 서비스 인터페이스 빌드
```bash
cd ~/Desktop/cobot2/rokey-b3-project2
git checkout feature/order-keywords && git pull origin feature/order-keywords
(cd ros_pkgs && source /opt/ros/jazzy/setup.bash && colcon build --packages-select rokey_interfaces)
```

## 2. 실행 (터미널 3개)
터미널마다 먼저:
```bash
cd ~/Desktop/cobot2/rokey-b3-project2
source /opt/ros/jazzy/setup.bash && source ros_pkgs/install/setup.bash
export ROS_DOMAIN_ID=70          # 세 터미널 모두 같은 번호
```

| 터미널 | 명령 |
|---|---|
| 1 잡기 코드 (지금은 가짜 서버) | `python3 pickplace_LLM/pickplace_sam3/tools/keywords_service_dummy.py` |
| 2 웹 | `cd pickup_web && python3 web_server.py --https` |
| 3 로봇 서버 (팔 없이) | `cd pickplace_LLM/pickplace_sam3 && python3 robot_server.py --keywords-only --priority weight` |

웹에서 콜라 2 · 컵라면 1 주문 → 터미널 1 에 `[dummy] 주문 N: ['coke', 'coke', 'cupnoodle']`

- 터미널 3 을 안 켜면 웹 주문이 **"재고 확인 중"에서 멈춥니다** (웹은 로봇 서버의 진행 상태를 기다림). `--keywords-only` 는 팔을 움직이지 않습니다.
- ⚠️ `robot_server.py` 를 `--keywords-only` **없이** 켜면 팔이 움직입니다.

## 3. 잡기 서비스 받기 (팀원 코드)
- 이름 `/pick_keywords_srv`, 타입 `rokey_interfaces/srv/PickKeywords` (`ros_pkgs/rokey_interfaces/srv/PickKeywords.srv`)
```
string[] keywords     # 집을 순서대로, 같은 상품은 개수만큼
int32 order_id
---
bool success
string message
```
```python
import rclpy
from rokey_interfaces.srv import PickKeywords

def handle(req, res):
    for kw in req.keywords:          # 여기서 잡기 (예: pick(kw))
        print(req.order_id, kw)
    res.success, res.message = True, f"{len(req.keywords)}개 받음"
    return res

rclpy.init()
node = rclpy.create_node("pick_keywords_server")
node.create_service(PickKeywords, "/pick_keywords_srv", handle)
rclpy.spin(node)
```
- 웹은 응답을 5초 기다립니다. **다 잡은 뒤 응답**하면 웹을 켜기 전에 `export PICKUP_KEYWORDS_TIMEOUT=120`
- 서비스가 없거나 응답이 늦어도 주문은 그대로 진행 (직원 화면에 "잡기 서비스 연결 안 됨" 등 알림)
- 명령줄로 시험: `ros2 service call /pick_keywords_srv rokey_interfaces/srv/PickKeywords "{keywords: ['coke','coke'], order_id: 1}"`

키워드 표 (`pickplace_LLM/pickplace_sam3/data/vision_labels.json` — 웹 · 로봇이 같이 읽음)

| 상품 | 콜라 | 사이다 | 펩시 | 컵라면 | 빼빼로 | 과자(쫄병) |
|---|---|---|---|---|---|---|
| 키워드 | coke | sprite | pepsi | cupnoodle | pepero | bag_snack |

표에 없는 상품(스팸 · 파인애플 등)은 키워드에서 빠집니다. 넣으려면 이 파일에 한 줄 추가 (예: `"spam_can": "spam"`) 후 웹 다시 켜기.

## 4. LLM
- 키: `pickplace_LLM/LLM_sam3/.env` 에 `OPENAI_API_KEY=...` (git 에 올리지 않기). 없으면 무게 순서
- 무게 순서로 바뀌는 경우: 키 없음 · 10초 넘음 · API 오류 · LLM 답이 개수 · 맨 위 전용(컵라면 · 과자 · 계란) 규칙에 어긋남
- 확인: 웹 로그 `[llm, 웹 계획] (6.5s)` / `[weight, 웹 계획] (0.0s)`, 직원 화면 픽업 표의 "담는 순서" (이유 포함)
- 지시문: `pickplace_LLM/packing_planner/prompts/system_ko.txt` (이전 규칙 8개 버전: `system_ko_rules8.txt`)
- LLM 끄기: 웹을 켜기 전에 `export PICKUP_PLAN_PRIORITY=weight`

## 5. 막힐 때
| 증상 | 해결 |
|---|---|
| 웹 주문이 "재고 확인 중"에서 멈춤 | 터미널 3 (`--keywords-only`) 켜기. 이미 멈춘 주문은 웹 재시작 |
| `No module named 'rokey_interfaces'` / 웹 로그 "불러오지 못해 서비스 호출을 끕니다" | 그 터미널에서 `source ros_pkgs/install/setup.bash` |
| 웹 로그 `→ no_service` | 잡기 서버가 안 켜졌거나 `ROS_DOMAIN_ID` 가 다름 |
| 가짜 서버가 "기다리는 중"에서 그대로 | 정상 — 웹에서 주문하면 한 줄 나옴 |
| 웹 로그 "데모 모드" | 웹 터미널에서 ROS source 안 함 (데모 모드는 서비스를 안 부름) |

더 자세히: [docs/pick_keywords.md](docs/pick_keywords.md) (데이터 형식 · 웹 없이 보내는 도구 `tools/send_order.py` · `tools/order_listener.py`)
