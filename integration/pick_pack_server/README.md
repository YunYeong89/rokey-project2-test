# pick_pack_server — 웹 키워드 → 물건마다 잡기 → 놓기 연결 노드

웹(pickup_web)이 주문마다 `/pick_keywords_srv` 로 보내는 잡기 키워드를 받아,
물건마다 **놓을 자리 준비 → 잡기(원준) → 놓기(세진)** 를 반복하고 끝나면 웹에 대답합니다.
잡기 · 놓기는 바꿔 끼울 수 있고 기본은 둘 다 가짜(fake)라 로봇이 움직이지 않습니다.

```
웹 ──/pick_keywords_srv {keywords: [coke, coke, bag_snack], order_id}──▶ pick_pack_server
                                                                        │ 물건마다
                                                    placer.prepare ─▶ picker.pick ─▶ placer.place ─▶ (pause 확인)
웹 ◀──/order_status {state: picking, current: cola, done: 1, total: 3}──┤ 진행률 (picking 만)
웹 ◀──대답 success + message JSON {"picked", "skipped", "reason"}───────┘ 끝 (완료/오류는 대답으로만)
```

| 파일 | 역할 |
|---|---|
| `pick_pack_server.py` | ROS 층 (서비스 · 토픽 · MultiThreadedExecutor). 반복은 runner 에 넘김 |
| `runner.py` | ROS 없는 반복 · 상태 · 안전 규칙 (단위 테스트 대상) |
| `backends/fake.py` | 가짜 잡기 (N초 뒤 성공, 실패 확률 · 단계) · 가짜 놓기 (바로 성공) |
| `backends/manual.py` | 사람이 받기: Enter 또는 `/pick_pack/handed_over` |
| `backends/wonjun_exec.py` | 원준 `vision_project pick` 을 물건마다 `docker exec` 로 실행 |
| `backends/sejin.py` | 세진 `PickPlace` 로 봉투에 놓기 (import 만, 세진 코드는 안 고침) |
| `labels.py` | 키워드 ↔ 상품 id ↔ CLIP 문장 (`pickplace_sam2/data/vision_labels.json`) |
| `joblog.py` | 콘솔 + `runtime/pick_pack_log.jsonl` (git 제외) |

## 인터페이스

| 방향 | 이름 | 타입 | 내용 |
|---|---|---|---|
| 받음 | `/pick_keywords_srv` | `rokey_interfaces/srv/PickKeywords` | 웹 주문. 하나라도 못 담으면 `success=False`. 처리 중이면 바로 `success=False, message="busy"` |
| 보냄 | `/order_status` | `std_msgs/String` | `{"order_id", "state": "picking", "current": 웹 상품 id, "done", "total", "message"}` — 대답을 보낸 뒤에는 그 주문 것을 보내지 않음 |
| 보냄 | `/robot_status` | `std_msgs/String` (1초마다) | `{"state": idle/picking/paused/stopped, "order_id", "done", "total", "current", "paused", "holding", "step", "reason"}` |
| 받음 | `/pick_pack/pause` · `/pick_pack/resume` | `std_srvs/srv/Trigger` | 바로 대답. 실제로는 **지금 물건을 놓은 뒤(빈손)** 멈춤 |
| 받음 | `/pick_pack/handed_over` | `std_srvs/srv/Trigger` | manual: 사람이 물건을 받음 / 멈춘(stopped) 뒤: 사람이 빈손을 확인 → 다음 주문을 받음 |
| 받음 | `/detect_obj/detections` | `std_msgs/String` | 원준 pick 결과 (`--picker wonjun_exec` 일 때만) |

대답 message 예: `{"picked": {"cola": 2}, "skipped": [{"pid": "snack_bag", "keyword": "bag_snack", "reason": "봉투 자리 없음"}], "reason": "못 담은 물건 있음", "holding": false}`
웹은 `success=False` 면 주문을 오류로 하고 직원 화면에 알립니다 (message 는 주문 기록 `keywords_call` 에 남음).

## 안전 규칙 (runner.py)

| 상황 | 처리 |
|---|---|
| 잡기 전 단계 실패 (`stage=before_grasp`, `grip_detected` 아님) | 한 번 더 → 그래도 실패면 **그 물건 건너뜀**, 다음 물건 계속 |
| 봉투 자리 없음 (`prepare` 가 False) | 잡기 전이라 안전 → 건너뜀 |
| 잡은 뒤 실패 · `grip_detected=true` 인 실패 · 단계 모름 · 시간 초과 · 결과 없음 · 놓기 실패 · 자리 준비 중 오류 | **들고 있을 수 있음 → 멈춤**, 실패로 대답, `/robot_status holding=true`, 남은 물건은 "앞에서 멈춰 시도 안 함" |
| 멈춘 뒤 새 주문 | 거절 (`reason: "holding: ..."`) — 사람이 로봇을 확인하고 `ros2 service call /pick_pack/handed_over std_srvs/srv/Trigger` |
| 처리 중 새 주문 | 바로 `busy` |
| 서버를 끔 (Ctrl+C · SIGTERM) | 기다리던 주문에 실패로 대답 ("pick_pack_server 가 꺼짐 — 사람이 확인") |

## 실행

```bash
cd ~/Desktop/cobot2/rokey-b3-project2
source /opt/ros/jazzy/setup.bash
source ros_pkgs/install/setup.bash          # rokey_interfaces (없으면: cd ros_pkgs && colcon build)
cd integration/pick_pack_server
python3 pick_pack_server.py                 # 가짜 잡기 · 가짜 놓기 (기본)
```

### 옵션

| 옵션 | 기본 | 설명 |
|---|---|---|
| `--picker` | `fake` | `fake` / `wonjun_exec` (진짜 로봇) |
| `--placer` | `fake` | `fake` / `manual` (사람이 받기) / `sejin` (진짜 로봇) |
| `--real` | 꺼짐 | `wonjun_exec` · `sejin` 을 켜려면 꼭 필요. 시작 전에 `yes` 입력을 받음 |
| `--pick-timeout` | fake 30 · wonjun 300 | 잡기 한 번 시간 제한(초). 넘으면 멈춤 (원준 프로세스는 pkill) |
| `--place-timeout` | 180 | 놓기 시간 제한(초). manual 이면 `--handover-timeout + 10` 이상 |
| `--prepare-timeout` | 120 | 자리 준비 · 주문 시작 · 끝 시간 제한(초) |
| `--pick-retries` | 1 | 잡기 전 단계 실패를 몇 번 더 시도할지 |
| `--fake-pick-sec` · `--fake-fail-rate` · `--fake-fail-stage` | 2 · 0 · before_grasp | 가짜 잡기 |
| `--handover-timeout` | 120 | manual: 사람이 받을 때까지(초) |
| `--container` · `--wonjun-arg` | vision · 없음 | wonjun: 컨테이너 이름, pick 에 더 줄 인자 (예: `--wonjun-arg=--gripper-ip --wonjun-arg=192.168.1.1`) |
| `--sejin-gripper` · `--sejin-detector` · `--shelf-z` | ros · 세진 기본 · fixed_shelf.json | sejin: 그리퍼 연결, 봉투 인식기, 선반 면 높이(mm, held_grasp_h 계산) |
| 환경 `PICK_PACK_RUNTIME_DIR` | `runtime/` | 작업 기록 · 원준 출력 폴더 |

### 웹과 같이 띄우는 순서 (진짜 로봇)

1. 두산 드라이버(bringup) · RealSense 카메라 — 호스트에서
2. 원준 vision 컨테이너: `docker start vision` (처음이면 원준 `docker/run.sh`)
3. **세진 `robot_server.py` 는 반드시 끔** (같은 로봇에 명령이 겹침 · 웹 /order 를 받아 따로 담기 시작함)
4. pick_pack_server (아래 예시)
5. 웹: `cd pickup_web && PICKUP_COMPLETE_BY_SERVICE=1 PICKUP_KEYWORDS_TIMEOUT=900 python3 web_server.py`

모두 같은 `ROS_DOMAIN_ID` 여야 합니다. 원준 pick 에는 pick_pack_server 의 `ROS_DOMAIN_ID` 를 `docker exec -e` 로 넘깁니다.

### 단계별 실행 예시 (한 단계씩 확인하고 다음으로)

```bash
# 0) 로봇 없이 흐름만
python3 pick_pack_server.py
python3 pick_pack_server.py --placer manual --fake-pick-sec 1          # 사람이 받는 흐름 (Enter / handed_over)

# 1) 원준 잡기 + 사람이 받기 — 물건 1개
python3 pick_pack_server.py --picker wonjun_exec --placer manual --real
ros2 service call /pick_keywords_srv rokey_interfaces/srv/PickKeywords "{keywords: ['coke'], order_id: 901}"
#    → 같은 물건 2개: "{keywords: ['coke','coke'], order_id: 902}"
#    → 섞기:         "{keywords: ['coke','bag_snack','cupnoodle'], order_id: 903}"
#    (그다음 웹 주문으로)

# 2) 원준 잡기 + 세진 놓기 — 물건 1개부터
python3 pick_pack_server.py --picker wonjun_exec --placer sejin --real --shelf-z 228
ros2 service call /pick_keywords_srv rokey_interfaces/srv/PickKeywords "{keywords: ['coke'], order_id: 911}"
```

중간에: `ros2 service call /pick_pack/pause std_srvs/srv/Trigger` · `.../resume` · `ros2 topic echo /robot_status`

## PICKUP_KEYWORDS_TIMEOUT (웹이 대답을 기다리는 시간)

웹은 완료 모드에서 대답을 **180초**(기본) 기다리고, 넘으면 주문을 오류로 합니다. 그 뒤 온 대답은 무시합니다.

```
필요 시간 ≈ 주문 시작 + 물건 수 × (자리 준비 + 잡기 × (1 + 재시도) + 놓기) + 여유 + 일시 정지한 시간
```

- 실제 걸린 시간은 `runtime/pick_pack_log.jsonl` 의 `item` 사건 `seconds` 로 재서 맞추기
- 권장 시작값
  - fake: 기본 180 으로 충분 (물건당 약 2초)
  - wonjun + manual: 물건 3개 × (잡기 최대 300 + 받기 120) → `PICKUP_KEYWORDS_TIMEOUT=1300`
  - wonjun + sejin: 처음엔 `1500` 으로 크게 잡고, 기록을 보고 줄이기
- 웹이 먼저 오류로 끝내도 pick_pack_server 는 그 주문을 계속 담습니다. 이 동안 새 주문은 `busy` 로 거절됩니다.
- pause 를 오래 하면 웹 시간이 지나 오류가 될 수 있습니다.

## 원준 잡기 (wonjun_exec)

- 실행: `docker exec -e ROS_DOMAIN_ID=.. vision bash -c "source /opt/ros/jazzy/setup.bash && source /opt/dsr_ws/install/setup.bash && source /ros2_ws/install/setup.bash && exec ros2 run vision_project pick --normal --instruction '<CLIP 문장>' --headless"`
- 원준 pick 은 **끝나도 종료하지 않습니다** → 결과는 `/detect_obj/detections` 의 `state: picked` / `state: error` 로 받고, 받으면 `docker exec vision pkill -f "vision_project pick"` 으로 끕니다 (exec 클라이언트를 죽여도 안쪽은 남음). 시작 전에도 남은 pick 을 정리합니다.
- 잡기 전/후 판단: `state_at_failure` 가 `picking` · `picked` 면 잡은 뒤(멈춤), 그 밖이면 잡기 전(재시도 → 건너뜀), 없으면 모름(멈춤)
- 끝난 자세: 물건을 쥔 채 10mm 들고 150mm 뺀 곳. 다음 pick 은 시작하자마자 HOME → SCAN 으로 움직이므로 놓은 뒤에만 실행 (runner 순서가 보장)
- 출력: `runtime/wonjun_logs/`
- CLIP 문장: `vision_labels.json` 의 `clip_instruction` (원준 코드가 `"a photo of a {문장}"` 으로 감싸므로 **관사 없이**)

**다음 할 일 (지금은 만들지 않음): 상주 방식** — pick 을 한 번 띄워 두고 `/vision_project/instruction` 토픽으로 다음 물건 이름을 보내면 모델을 다시 불러오지 않아 빠릅니다.
단, 이름을 받으면 원준 코드가 바로 SCAN 자세로 움직이므로 **빈손일 때(놓기가 끝난 뒤)만 다음 이름을 보내야** 합니다.

## 세진 놓기 (sejin)

세진 코드에 "들고 있는 물건만 놓기" 함수가 없어 이렇게 조합합니다 (세진 코드는 import 만).

| 단계 | 세진 함수 |
|---|---|
| 주문 시작 (빈손) | `PickPlace.new_bag()` · `use_box_guard()` · `ensure_bag()` |
| 자리 준비 (빈손, 잡기 전) | `prepare_basket(pid)` — None 이면 건너뜀 (봉투 안 물건을 옮길 수 있어 든 채로는 못 함) |
| 놓기 | `held_front=True` · `held_dir` · `held_grasp_h` 세팅 → `place_in_basket(pid)`. `PlaceFailed` 면 쥔 채 멈춤 |
| 주문 끝 | 빈손이 확실할 때만 `arm.movej(config.JREADY)` (그리퍼는 건드리지 않음) |

- `held_dir`: 원준 결과 `robot_tcp_mm_zyz_deg` 의 툴 z 축이 수평이면 그 방향, 아니면 세진 기본 (경고 로그)
- `held_grasp_h`: `TCP z - 10(원준 들기) - 선반 면 z` (`--shelf-z` 또는 `fixed_shelf.json`), 상품 높이 범위 밖이면 세진 기본(높이 절반) — 어떤 값을 어떻게 넣었는지 로그에 남김
- **절대 안 씀**: `DoosanArm.home()` (그리퍼를 엶), `RealBackend` (만들 때 home), `run_order` · `run_sequence` · `run_nearest` (세진 자기 잡기 + 끝에 home) — `tests/test_sejin_placer.py` 가 코드에서 확인

## 테스트 (로봇 · docker · ROS 없이)

```bash
cd integration/pick_pack_server && python3 -m unittest discover -s tests -v
```

- `test_runner.py`: 정상 3개, 재시도 후 성공, 잡기 전 실패 → 건너뜀, 잡은 뒤 · grip_detected · 단계 모름 · 시간 초과 · 예외 · 놓기 실패 → 멈춤, 자리 없음 → 건너뜀, busy, holding 거절 → handed_over, pause/resume, manual (서비스 · Enter · 시간 초과)
- `test_wonjun_exec.py`: docker · 토픽 흉내로 picked / error(잡기 전) / error(잡은 뒤) / 응답 없음 / 결과 없이 종료 / 지난 메시지 무시 / 명령 줄
- `test_sejin_placer.py`: 세진 클래스 가짜로 호출 순서 · home 미호출 · held 값, `--real` 확인 규칙

통합 확인 (ROS_DOMAIN_ID=42, 로봇 없이): 임시 `PICKUP_RUNTIME_DIR` + `PICKUP_COMPLETE_BY_SERVICE=1 PICKUP_PLAN_PRIORITY=weight python3 web_server.py`
+ `python3 pick_pack_server.py --placer manual --fake-pick-sec 1` → 웹 HTTP 로 "콜라 2 + 과자 1" 주문 → handed_over 3번 → 웹 수령 대기.

## 팀원 확인 필요

- **원준**: `clip_instruction` 문장 (실제 매대에서 CLIP 점수로), `pick --normal` 의 결과 메시지 형식 · `state_at_failure` 값이 바뀌지 않는지, 컨테이너 이름(`vision`) · 그리퍼 IP 인자, pick 한 번에 걸리는 시간
- **세진**: 원준이 수평으로 잡은 물건을 `held_front=True` 로 놓아도 되는지, `held_dir` · `held_grasp_h` 계산이 맞는지, `--shelf-z` 값, 주문 끝에 `movej(JREADY)` 만 하는 것이 맞는지
