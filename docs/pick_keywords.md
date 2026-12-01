# 담는 순서 · 잡기 키워드 (웹 계획 → 로봇)

웹(pickup_web)이 주문을 받을 때 담는 순서를 정해(LLM, 안 되면 무게 순서) 주문 기록에 저장하고 `/order` 에 `plan` 으로 함께 보냅니다.
로봇 서버(robot_server.py)는 그 순서를 그대로 쓰고(LLM 을 다시 부르지 않음), 순서를 정한 직후 팀원 잡기 코드용 키워드를 내보냅니다.

## 받는 방법 (팀원 잡기 코드)
- **ROS 토픽** `/pick_keywords` (`std_msgs/String`, 내용은 JSON 문자열) — 주문마다 한 번, 담는 순서를 정한 직후
- **파일** `pickplace_LLM/pickplace_sam3/data/last_keywords.json` — 같은 내용, 마지막 주문 것으로 덮어씀
- **로그** `담는 순서: 콜라(coke) → 콜라(coke) → 컵라면(cupnoodle) [llm, 웹 계획]`

```json
{"order_id": 7,
 "keywords": ["coke", "coke", "cupnoodle"],          // 집을 순서대로 (같은 상품은 개수만큼 반복)
 "sequence_ids": ["cola", "cola", "cup_ramen"],      // 우리 상품 id (keywords 와 같은 순서 · 길이)
 "names_ko": ["콜라", "콜라", "컵라면"],
 "source": "llm",                                    // "llm" 또는 "weight" (LLM 실패 · 개수 불일치 · 10초 넘음 · 키 없음)
 "skipped": [{"id": "pineapple", "count": 1, "name": "파인애플", "reason": "키워드 표에 없음 (data/vision_labels.json)"}],
 "reasons": [{"id": "cola", "name": "콜라", "keyword": "coke", "reason": "…"}],   // llm 일 때 단계별 이유
 "pack_ids": ["cola", "cola", "cup_ramen", "pineapple"],                          // 우리가 담는 전체 순서 (키워드 없는 상품 포함)
 "origin": "web", "adjusted": false}                 // 웹 계획에서 왔는지 · 재고 부족으로 개수가 바뀌어 조정했는지
```
(위 `//` 주석은 설명용 — 실제 JSON 에는 없음. 웹 계획이 없으면 `origin` · `adjusted` 가 없고 로봇이 스스로 정한 순서)

## 키워드 표 (한 곳에서만)
`pickplace_LLM/pickplace_sam3/data/vision_labels.json` — 웹과 로봇이 같은 파일을 읽음 (`logic/vision_labels.py`: `to_keyword(pid)`, `to_id(keyword)`)

| 우리 id | 키워드 |
|---|---|
| cola | coke |
| cider | sprite |
| pepsi | pepsi |
| cup_ramen | cupnoodle |
| pepero | pepero |
| snack_bag | bag_snack |

표에 없는 상품(파인애플 등)은 오류가 아니라 `keywords` 에서 빠지고 `skipped` 에 들어감 (`pack_ids` 에는 있음).

## 실행
```bash
# 로봇 서버 — 키워드만 (팔 · 카메라를 만들지 않음, 우리 집기 · 포장 안 함). 팀원 잡기 코드와 따로 시험할 때
python3 robot_server.py --keywords-only --priority weight     # 웹 계획이 오면 그 순서, 없으면 무게 순서
# 웹 서버 (주문 때 계획: PICKUP_PLAN_PRIORITY=llm 기본 / weight / off, PICKUP_PLAN_TIMEOUT=10)
python3 web_server.py
# 확인 (로봇 · 웹 서버 없이)
python3 pickup_web/plan_check.py cola=2 cup_ramen=1 pepsi=1                 # 웹 계획 (LLM)
python3 pickup_web/plan_check.py cola=2 cup_ramen=1 --priority weight
python3 pickplace_LLM/pickplace_sam3/keywords_check.py cola=2 cup_ramen=1 --priority weight   # 로봇 쪽 같은 함수
```
`--keywords-only` 없이 실행하면 예전처럼 우리 집기 · 포장까지 합니다. 상품마다 `run_steps()` → `pick_one(keyword, pid)` → `pack_one(pid)` (robot_server.py, 가상 · 고정 매대 백엔드) — 나중에 `pick_one` 만 팀원 코드로 바꾸면 됨.
