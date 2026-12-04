# 픽업대 CCTV

포장이 끝난 바구니는 픽업대 칸에 놓입니다(1번 왼쪽, 2번 오른쪽). QR 없이 가져가면 관리자에게 알립니다.

- **CCTV는 "도둑인가"를 판단하지 않습니다.** 사실만 웹에 보냅니다: 사람 있음/없음, 칸마다 바구니 있음/없음.
- **웹이 자기 장부와 비교해서 정합니다.** 장부에는 어느 칸에 어떤 주문이 있는지, QR 허가가 있는지가 있습니다. 결과는 정상, 확인 필요, 의심 → 경보 중 하나입니다.
- **최종 판단은 관리자가 합니다.** 관리자는 경보 영상을 보고 정상, 도난, 오인식 중 하나로 판정합니다.
- **CCTV가 꺼지거나 끊겨도 주문 · QR · 수령은 그대로 됩니다.** 그동안 칸은 QR 수령이나 만료 때 바로 비웁니다. 관리자 CCTV 탭 맨 위에는 "CCTV 연결 끊김 (도난 감지 꺼짐)"과 끊긴 시각이 뜹니다.

```
 카메라 ─▶ cctv_node.py (이 폴더, 별도 venv)          웹 web_server.py (pickup/cctv.py 장부)
           사람: MediaPipe Pose (CPU)   ── POST /api/cctv/event (사실) ──▶  비교 규칙 · 타이머
           칸: 빈 칸 사진과 비교         ◀─ GET /api/cctv/stream (SSE) ──  ready · authorized · expired · alarm · live
           최근 25초: 메모리 링 버퍼     ── POST /api/cctv/clip (경보 영상) ─▶ RUNTIME/cctv_clips (판정 · 24시간 뒤 삭제)
                                        ── POST /api/cctv/frame (관리자가 볼 때만) ─▶ 📹 CCTV 탭 실시간 (녹화 안 함)
```

같은 PC 안에서 localhost HTTP로만 통신합니다. ROS는 쓰지 않습니다. 인증은 `X-CCTV-Token` 헤더로 합니다.

## 맥북 실행 순서

`pickup_web` 폴더에서 실행합니다. 터미널은 세 개(웹, ROI 설정, CCTV)를 씁니다.

### 1. venv 만들기 (처음 한 번)

웹 환경(anaconda 등)은 건드리지 않습니다. mediapipe가 numpy 2.x와 opencv-contrib를 같이 깔기 때문에 CCTV용 venv를 따로 둡니다.

```bash
cd pickup_web
python3 -m venv cctv/.venv
cctv/.venv/bin/python -m pip install --upgrade pip
cctv/.venv/bin/python -m pip install -r cctv/requirements-cctv.txt
mkdir -p cctv/models
curl -L -o cctv/models/pose_landmarker_lite.task \
  https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task
brew install ffmpeg        # 경보 영상 H.264 (없으면: cctv/.venv/bin/python -m pip install imageio-ffmpeg)
```

- `cctv/.venv/`와 `cctv/models/`는 git에 올라가지 않습니다(`pickup_web/.gitignore`).
- 확인한 환경: Apple Silicon, Python 3.12, mediapipe 1.3.0, 프레임당 약 12ms(CPU).
- mediapipe 1.x에는 예전 `mp.solutions.pose`가 없어서 Tasks `PoseLandmarker`를 씁니다.

### 2. 토큰 만들기 (처음 한 번)

웹과 CCTV가 같은 `pickup_web/.env`를 읽습니다. `.env`는 git에 올라가지 않습니다.

```bash
python3 -c "import secrets; print('PICKUP_CCTV_TOKEN=' + secrets.token_urlsafe(24))" >> .env
```

토큰이 없어도 웹은 돌아갑니다. 웹을 켤 때 위 명령을 안내하고, CCTV API만 503을 돌려줍니다.

### 3. 웹 켜기 (터미널 1)

```bash
python3 web_server.py --mock
```

- 관리자 화면: http://localhost:8000/#cctv (admin / admin1234) → 📹 CCTV 탭
- 키오스크: http://localhost:8000/kiosk
- 손님 화면은 같은 와이파이의 휴대폰에서 엽니다. 서버가 켜질 때 주소를 출력합니다.

### 4. 칸 ROI 설정 (터미널 2, 처음 한 번 · 카메라를 옮기면 다시)

책상 위 두 자리에 테이프를 붙여 칸을 만듭니다. 칸을 비운 상태로 실행합니다.

```bash
cctv/.venv/bin/python -m cctv.setup_roi              # 맥북 내장 카메라
```

- 창에서 마우스로 1번 칸(왼쪽)을 드래그하고, 이어서 2번 칸(오른쪽)을 드래그합니다.
- 두 칸이 비어 있고 사람이 화면 밖에 있을 때 `s`를 누르면 저장합니다. 이때 화면이 "빈 칸 기준 사진"이 됩니다.
- `1` / `2`는 그 칸을 다시 그립니다. `r`은 모두 지우고, `q`는 저장하지 않고 끝냅니다.
- 저장 위치: `data/runtime/cctv/roi.json`(칸 사각형 + 기준값)과 `data/runtime/cctv/empty_base.png`
- 조명이 바뀌었으면 칸은 그대로 두고 기준 사진만 다시 찍습니다: `cctv/.venv/bin/python -m cctv.setup_roi --rebase`

### 5. CCTV 켜기 (터미널 3)

```bash
cctv/.venv/bin/python -m cctv.cctv_node --show       # --show: 이 PC에 확인 창 (q로 종료)
```

옵션:
- `--camera 1`: USB 웹캠
- `--web http://127.0.0.1:8000`: 웹 주소
- `--fps 10`: 처리 fps
- `--pose-every 3`: 사람 감지를 몇 프레임마다 할지
- `--video 파일.mp4`: 카메라 대신 영상 파일

웹을 먼저 켜지 않아도 됩니다. CCTV는 2초마다 다시 연결을 시도하고, 붙으면 지금 칸 상태를 다시 보냅니다.

## 시연 (이번 단계 완료 기준)

먼저 "🔔 경보음 켜기"를 한 번 누릅니다. 브라우저 자동 재생 제한 때문에 한 번 눌러야 소리가 납니다.

1. **정상**
   1. 손님 화면에서 주문하면 담기 완료 화면에 "1번 칸에서 찾아가세요"가 뜹니다.
   2. 1번 칸에 상자를 놓습니다. CCTV 탭의 1번 칸이 "수령 대기"가 됩니다.
   3. 키오스크에서 QR을 찍으면 "1번 칸에서 바구니 A-001을 가져가세요"가 뜹니다.
   4. 상자를 가져가면 기록에 "정상 수령"이 남습니다. 경보는 없습니다.
2. **도둑**
   1. 상자를 놓은 뒤 QR 없이 가져갑니다.
   2. 기록에 "QR 없이 비었어요"가 남습니다.
   3. 10초 뒤 경보음이 나고 경보 카드가 뜹니다.
   4. 카드를 누르면 영상(칸이 빈 순간 7초 전 + 3초 후)을 재생하고 다운로드할 수 있습니다. 판정하면 영상은 지워지고 기록만 남습니다.
3. **지나가는 사람**: 칸을 건드리지 않고 지나갑니다. 사람 있음/없음만 바뀌고 경보는 없습니다.

## 규칙 (웹 `pickup/cctv.py`, 시간은 환경 변수로 바꿀 수 있음)

| 웹 장부 | CCTV | 판단 |
| --- | --- | --- |
| 칸 배정 | `slot_filled` | 놓임 확인 → 수령 대기 |
| QR 허가 (60초, `PICKUP_CCTV_AUTH_SEC`) | `slot_empty` | 정상 수령 → 칸 해제, 기다리던 주문 배정 |
| 허가 없음 | `slot_empty` | 의심: 10초(`PICKUP_CCTV_SUSPECT_SEC`) 안에 QR → 정상 / 다시 놓임 → 취소 / 지나면 경보 |
| 허가 60초가 지났는데 칸이 그대로 | (변화 없음) | 관리자 화면에 "확인 필요"만. 그 뒤 허가 없이 비면 의심 → 경보 |
| 만료된 주문 | `slot_empty` | 경보 없이 "직원 정리"로 기록 |
| 배정 없음 (빈 칸) | `slot_filled` | 관리자 화면에만 "확인 필요" |
| QR은 다른 칸 | `slot_empty` | 착오 30초. `PICKUP_CCTV_MISTAKE=1`일 때만 켜짐, 지금은 꺼 둠 (꺼지면 일반 의심) |

- QR을 찍으면 주문은 지금처럼 바로 "수령 완료"가 됩니다(손님 화면, 키오스크, 봉투 사진 삭제). 칸만 60초 허가 뒤 `slot_empty`가 오면 해제합니다.
- 칸 배정: 1번 칸을 먼저 씁니다. 둘 다 차 있으면 대기열에 넣습니다. QR은 기다리지 않고 바로 발급되고, 손님 화면에는 "칸이 비면 칸 번호를 알려 드려요"가 뜹니다.
- `slot_filled`가 오지 않아도 주문은 막히지 않습니다. 맥북 시험에서는 사람이 상자를 놓습니다.
- 관리자 "칸 비우기" 버튼: CCTV가 놓쳤을 때 장부에서 칸을 직접 비웁니다.

## 칸 판단 (모델 없음, `slots.py`)

- **비교**: 칸 ROI를 빈 칸 기준 사진과 비교합니다. 4×4 평균을 낸 뒤, 픽셀의 색 · 밝기 차이(채널 최댓값)가 `pixel_threshold`(35) 이상인 비율이 `fill_ratio`(30%)를 넘으면 "있음"입니다.
- **가림**: 사람 관절(어깨, 손목, 손가락, 엉덩이)이 칸 ROI에서 20px 안에 있으면 판단을 멈춥니다. 비켜난 뒤 1.5초(`stable_sec`) 동안 같은 상태여야 바뀐 것으로 봅니다.
- **기준값 바꾸기**: `roi.json`의 같은 이름을 고칩니다.
- **나중에 쓸 자리**: `"method": "aruco"`(칸 바닥 마커)와 `"mask_rects"`(로봇 팔이 지나가는 영역)는 자리만 있습니다. 지금은 diff로 동작합니다.
- **조명**: 조금 바뀌는 것은 괜찮습니다. 많이 바뀌면 `--rebase`로 기준 사진을 다시 찍습니다.
- **카메라 위치**: 사람 감지는 몸통(어깨, 엉덩이)이 보여야 잘 됩니다. 칸이 서로 가리지 않게 위쪽 대각선에 둡니다.

## 영상과 개인정보

- **평소**: 메모리 링 버퍼(최근 25초)에만 둡니다. 디스크에 쓰지 않고, 녹화하지 않습니다.
- **경보 때만 저장**: 칸이 빈 순간 7초 전 + 3초 후(`PICKUP_CCTV_CLIP_PRE_SEC` / `_POST_SEC`)를 H.264 mp4로 만들어 올립니다. 브라우저 재생을 위해 ffmpeg `libx264 -preset veryfast`, yuv420p, faststart를 씁니다. 사진 1장도 함께 올립니다.
- **저장 위치**: `data/runtime/cctv_clips/`. 관리자가 판정하거나 24시간이 지나면 삭제합니다. git에 올라가지 않습니다.
- **실시간 화면**: 관리자가 CCTV 탭을 보고 있을 때만 보냅니다(MJPEG, 30초 1회 티켓). 저장하지 않습니다.
- **얼굴 인식은 하지 않습니다.** 사람은 관절 좌표로만 다룹니다.
- 시연에서는 "도난 판정"이 아니라 "관리자 확인 요청"이라고 표현합니다. 픽업대에 "CCTV 촬영 중" 안내문을 붙입니다.

## 맥 카메라 권한 (오류가 날 때)

```
OpenCV: not authorized to capture video (status 0), requesting...
OpenCV: camera failed to properly initialize!
[cctv] 카메라를 열지 못했어요 (번호 0).
```

CCTV를 실행한 앱(터미널, iTerm, VS Code)에 카메라 권한이 없을 때 나는 오류입니다.

1. 시스템 설정 → 개인정보 보호 및 보안 → 카메라 → 그 앱을 켭니다.
2. 그 앱을 완전히 종료(⌘Q)했다가 다시 열고 실행합니다.
3. 처음에는 권한을 묻는 창이 뜰 수 있습니다. "허용"을 누릅니다.
4. 다른 앱(FaceTime, Zoom, 브라우저 키오스크 카메라)이 카메라를 쓰고 있으면 닫아 봅니다.
5. USB 웹캠이면 `--camera 1`(또는 `2`)로 번호를 바꿔 봅니다.

## 테스트 (카메라 없이)

```bash
python3 -m pytest tests/test_cctv_rules.py tests/test_cctv_slots.py -v
```

- **test_cctv_rules.py**: 가짜 이벤트와 가짜 시계로 비교 규칙을 시험합니다. 정상, 도둑, 10초 안에 QR, 다시 놓음, 확인 필요, 직원 정리, 칸 대기열, CCTV 끊김 · 오류에도 주문 흐름 정상, 토큰, 경보 영상 판정 · 24시간 삭제를 봅니다. 웹을 `--mock`으로 띄워 SSE · 업로드 · MJPEG도 HTTP로 확인합니다.
- **test_cctv_slots.py**: 코드로 만든 이미지(빈 칸, 상자, 사람 팔 가림, 조명)로 칸 판단 · 가림 · 1.5초 안정화를 시험합니다. mp4가 h264 / yuv420p인지도 확인합니다.

## 나중에 (이번에는 하지 않음)

- 카메라로 손님이 키오스크 앞에 서 있었는지 보고, QR 없이 가져가도 "확인 필요"(낮은 등급)로 처리
- 착오 규칙 켜기 + 키오스크 음성 안내
- 로봇이 칸으로 미는 동작(원준 `place` 노드), 로봇 팔 영역 마스크, ArUco 마커
