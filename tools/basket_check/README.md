# basket_check — 비닐봉투 · 장바구니 인식 테스트

로봇이 비면 바로 "봉투(장바구니) 인식 → 빈칸 지도 → 물건 배치 계획"을 확인하기 위한 도구입니다.
세진 코드(`pickplace_LLM/pickplace_sam2`)는 **import 만** 하고 고치지 않습니다. 결과는 모두 `out/`(git 제외)에 씁니다.

| 파일 | 하는 일 | 로봇 |
|---|---|---|
| `camera_only.py` | 카메라(또는 저장한 npz)로 BAG_SHOTS(3)장 → 세진 봉투 인식 → 검출 성공/실패 · 중심 거리 · 겹친 그림 | 필요 없음 |
| `capture_basket.py` | 봉투 촬영 자세에서 컬러 · 깊이 · 내부값 · TCP 를 npz 로 저장 | **기본은 안 움직임** |
| `plan_basket_offline.py` | npz 로 세진 `ensure_bag → prepare_basket → scan_basket → place_in_basket` 를 가상 팔로 재생 | 없음 (계산만) |
| `fake_camera.py` | 합성 장면이나 npz 를 `/camera/...` 토픽으로 발행 (73 전용) | 없음 |
| `synth.py` | 합성 봉투 장면 npz (카메라 없을 때 도구 확인용) | 없음 |
| `common.py` | 도메인 규칙, positions.json, npz 형식, 자세 · TCP 점검, 그림 | — |

## 준비 (한 번)

```bash
# 이 노트북에 이미 설치됨 (2026-12-02): torch CPU · torchvision · transformers 5.25 + 모델 캐시 (~/.cache/huggingface, 약 800MB)
python3 -m venv --system-site-packages ~/venvs/basket
~/venvs/basket/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/venvs/basket/bin/pip install "transformers>=5.0" "numpy<2"
```

터미널마다:
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot1_ws/ws_cobot_pjt/ws_dsr/install/setup.bash      # = sod (두산 드라이버 · DSR_ROBOT2)
cd ~/Desktop/cobot2/rokey-b3-project2/tools/basket_check
alias py=~/venvs/basket/bin/python
export HF_HUB_OFFLINE=1                                        # 모델은 캐시에서만 (인터넷 없이)
```

## 규칙

| 실행 | ROS_DOMAIN_ID |
|---|---|
| `capture_basket.py` (옵션 없음: **지금 자세에서 촬영만**, 팔은 절대 안 움직임) | 70(실물) · 73 모두 |
| `capture_basket.py --move` · `--fake-camera`, `fake_camera.py` | **73 에서만** (70 이면 거부) |
| `camera_only.py` · `plan_basket_offline.py` · `synth.py` | 아무 데나 (로봇과 통신 안 함) |

- `~/.bashrc` 기본이 70 이라, **가상 시험 터미널마다** 아래 두 줄이 필요합니다.
  ```bash
  export ROS_DOMAIN_ID=73
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  ```
- `--move` 는 BASKET_VIEW_POSE 로 **저속 movej 한 번**(기본 10 deg/s, `--vel`), 실행 전 `y/N`. 그리퍼 · home() 없음.
- positions.json 에 봉투 촬영 자세가 없으면(세진 예시값) `--move` 거부. 가상 로봇 시험만 `--allow-example-pose`.
- positions.json 은 `--positions 경로` 로 줍니다 (세진 폴더에 복사하지 않음).
- 장바구니처럼 봉투가 아니면 `--bag-prompt "plastic shopping basket"` (이 실행에만, 세진 config 는 그대로).
  단단한 장바구니는 `--box-wall <벽 높이 mm>`, 비닐봉투는 `--box-wall 0` (plan_basket_offline).

### npz 키 (`capture.npz`)

`color` (N,H,W,3 BGR) · `depth` (N,H,W uint16 mm, 컬러에 맞춘 깊이) · `intrinsics` [fx, fy, ppx, ppy] · `image_size` [가로, 세로] ·
`tcp_posx` [x,y,z,rx,ry,rz] (mm · deg ZYZ, 없으면 NaN) · `tcp_posj` (deg) · `tcp_source` (robot / assumed_fk / none) ·
`camera_source` (ros_camera / fake_camera / synthetic) · `basket_view_pose` · `basket_center` · `basket_size` · `basket_yaw` ·
`positions_file` · `ros_domain_id` · `created` · `meta` (JSON: 자세 점검 · TCP 점검 · 속도 …)

## 지금 (로봇 · 카메라 없이) 확인

```bash
py synth.py --out out/synth.npz                    # BASKET_VIEW_POSE 에서 본 합성 봉투 + 물건 2개
py synth.py --empty --out out/empty.npz            # 빈 봉투
py camera_only.py --npz out/synth.npz              # 봉투 검출 · 중심 거리 · 겹친 그림
py plan_basket_offline.py out/empty.npz --box-wall 0 --items cola,cola,cup_ramen,snack_bag,pepero
python3 -m unittest discover -s tests -v           # 안전 규칙 · 파일 형식
```

## 가상 로봇(sodvir)으로 capture_basket 시험 — 터미널 3개, 모두 73

```bash
# 터미널 1: 가상 로봇 (Docker 에뮬레이터 dsr01_emulator + RViz, 127.0.0.1 — 실물에 연결 안 함)
export ROS_DOMAIN_ID=73
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
sod
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual host:=127.0.0.1 port:=12345 model:=m0609

# 터미널 2: 캡처 (가짜 카메라는 같은 프로세스에서 /camera/... 발행)
export ROS_DOMAIN_ID=73
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash && sod && cd ~/Desktop/cobot2/rokey-b3-project2/tools/basket_check
~/venvs/basket/bin/python capture_basket.py --show-pose                         # 로봇 없이 예시 자세 계산
~/venvs/basket/bin/python capture_basket.py --fake-camera                       # 지금 자세 촬영만 (TCP 읽기 · npz)
~/venvs/basket/bin/python capture_basket.py --fake-camera --move --allow-example-pose   # 저속 movej, y/N → 촬영

# 터미널 3: 결과 재생 (도메인 상관없음)
~/venvs/basket/bin/python plan_basket_offline.py out/<시각>_capture/capture.npz --box-wall 0
```

가상 로봇은 TCP 를 정하지 않아 **플랜지 자세**를 알려 줍니다 → 출력에 `[TCP 설정] ⚠️ 로봇 TCP = 플랜지` 가 나오고
카메라 좌표가 200mm 어긋납니다 (상자 벽 모드는 세진 검사가 거부). 가상 시험은 흐름 확인용이고, 좌표는 실물에서 봅니다.

## 로봇이 비면 할 순서 (실물, 70)

1. **다른 프로그램이 꺼져 있는지** — 같은 로봇에 명령이 겹치면 안 됨
   ```bash
   ps -eo pid,args | grep -E "robot_server|pick_pack_server" | grep -v grep     # 아무것도 안 나와야 함
   ```
2. **로봇 · 카메라 켜기** (터미널 1, 2 — 도메인 70 그대로)
   ```bash
   sod && roboton                                            # 터미널 1: 실물 bringup (192.168.1.100)
   realsense                                                 # 터미널 2: D435 (1280x720 컬러, 848x480 깊이, 정렬)
   rs-enumerate-devices | head -5   # (선택) D435 가 USB 3.x 로 잡혔는지 — "Usb Type Descriptor : 3.2"
   ```
3. **팔을 봉투 촬영 자세로** — 펜던트로 직접 (positions.json 의 봉투 촬영 자세 또는 카메라가 봉투 위 약 45cm 에서 내려다보게).
   실물에서는 `--move` 를 쓰지 않습니다 (73 전용).
4. **캡처** (터미널 3, 70 그대로 — 팔은 안 움직임)
   ```bash
   ~/venvs/basket/bin/python capture_basket.py --positions ~/받은/positions.json
   ```
   출력 확인: `✅ 아래를 봄`, `✅ 봉투 중심 위쪽`, **`[TCP 설정] ✅ 로봇 TCP = 그리퍼 끝`** (⚠️ 면 펜던트 TCP 설정부터)
5. **재생 · 확인**
   ```bash
   py camera_only.py --npz out/<시각>_capture/capture.npz --positions ~/받은/positions.json
   py plan_basket_offline.py out/<시각>_capture/capture.npz --positions ~/받은/positions.json --box-wall 0      # 비닐봉투
   py plan_basket_offline.py out/<시각>_capture/capture.npz --positions ~/받은/positions.json --bag-prompt "plastic shopping basket"   # 장바구니
   ```
6. **결과 보기**: `out/<시각>_camera_only/result.png` (빨강 = 깊이 0, 파랑 = 봉투, 초록 = 직사각형, 노랑 + = 찾을 점, 오른쪽 = 빈칸 지도),
   `out/<시각>_plan/bag.png` · `step<k>_<상품>.png` · `plan.log`

봉투 종류 · 위치를 바꿔 3~5번 반복하고 아래 표를 채웁니다 (매번 4~5단계).

| # | 봉투 종류 | 위치 · 방향 (기준 자리에서) | 안에 든 것 | 검출 (n/3) | 중심 거리 (mm, ≤200) | 장마다 차이 (mm, ≤15) | 마스크 안 깊이 (%, ≥40) | 배치 (자리 찾음/시도) | 메모 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 흰 비닐봉투 | 기준 자리, 똑바로 | 없음 | | | | | | |
| 2 | 흰 비닐봉투 | 오른쪽 5cm, 20° 돌림 | 없음 | | | | | | |
| 3 | 흰 비닐봉투 | 기준 자리 | 컵라면 1 | | | | | | |
| 4 | 장바구니 (`--bag-prompt`) | 기준 자리 | 없음 | | | | | | |
| 5 | 구겨진 비닐봉투 | 기준 자리 | 과자 1 | | | | | | |

## 알아 둘 것

- **CPU 만** 있어 봉투 인식이 사진 한 장에 약 9초입니다 (3장 30초 안팎, 첫 실행은 모델 로드 포함).
- `plan_basket_offline.py` 는 사진이 고정이라, 놓았다고 기록한 물건의 **윗면을 사진에 그려 넣어** 다음 물건 계획에 반영합니다 (`--no-paint` 로 끔).
  옆면 · 실제 모양은 반영되지 않으니 배치 결과는 참고용입니다.
- `--assume-view-pose` (camera_only): TCP 없는 사진을 BASKET_VIEW_POSE 에서 찍었다고 보고 계산 — 좌표 · 거리는 대략.
- 세진 `bag_check.py` 와 달리 세진 `data/bag_rect.json` · `last_bag.jpg` 를 덮어쓰지 않습니다 (출력 경로를 이 프로세스에서만 바꿈).
