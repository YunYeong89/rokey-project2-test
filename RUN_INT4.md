# int4 실행 안내 — test1 스택 + 로봇 2대 + 관제 · 웹

robot1(정찰)이 스스로 돌아다니며 지도를 만들고 사람을 찾는다 → 웹에 후보가 뜬다 → [지원] 을 누르거나 15초가 지나면 robot2(보급)가 다녀온다 → robot1 은 이어서 탐색하고 기지로 돌아온다.

> **위치는 시뮬레이터가 알려 준다.** `/robotN/odom` 은 Isaac 의 정답 위치다. 기본 실행 (`--slam off`) 은 그 위치에 라이다 · 깊이를 찍어 지도를 만든다.
> `--slam on` 은 slam_toolbox 의 지도와 위치로 다니지만 odom 이 정답이라 쉬운 조건이다. 실제 로봇에 그대로 쓸 수 있다는 뜻은 아니다.

## 빠른 실행 (launch)
시연과 제출은 이것을 쓴다. 설치와 빌드 (1, 2절) 를 마친 뒤, 저장소 맨 위 폴더에서:
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=77          # 두 노트북이면 같은 값

# 노트북 한 대
ros2 launch ares_bringup full_mission.launch.py

# 노트북 두 대: GPU 노트북 / 관제 노트북 (어느 쪽을 먼저 켜도 된다)
ros2 launch ares_bringup robot_sim.launch.py
ros2 launch ares_bringup control_center.launch.py
```
(관제 노트북의) 브라우저에서 `http://localhost:5175` → **출동**. **끄기: `Ctrl+C` 한 번** (시험에서 2 ~ 6초에 모두 꺼졌다, 두 번 누르지 말고 기다린다).

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `slam:=on` | `on` | `off` / `shadow` / `on`. 두 노트북에 같은 값을 준다 |
| `people:="0.0,0.8,90;5.5,3.2,0,side"` | 시험 배치 3명 | `x,y,방향[,자세]` 를 `;` 로 잇는다 (따옴표 필요). 시뮬 쪽에만 쓰인다 |
| `yolo:=finetuned` | `base` | 누운 사람에게 필요. 가중치 파일을 따로 받는다 (아래). 입력 크기는 저절로 640 |
| `side:=fov120` | `off` | robot1 카메라를 120도로 넓게. 옆 사람을 덜 놓친다 ([비교](int4/slam_records/E25_side/README.md)) |
| `seed:=3` | 없음 | 사람 자리 · 자세와 로봇 출발 자리를 무작위로. 같은 씨앗 = 같은 배치 (`people` 은 무시) |
| `wall_mode:=one_side` | `both` | 한쪽 벽만 따라가는 탐색. 배치에 따라 빨라지기도 느려지기도 한다 ([비교](int4/slam_records/E26_wall/README.md)) |
| `headless:=false` | `true` | Isaac 창을 연다 (느려진다: RTF 약 0.45) |
| `lidar1:=rtx`, `lidar2:=rtx` | `ray` | 라이다 종류 |
| `time_limit:=600` | `600.0` | 임무 제한 시간 [s] |
| `log_dir:=~/ares_logs/demo1` | `~/ares_logs/int4/launch_날짜_시각` | 노드별 로그 (`sim.log`, `mapper.log` ...) |

`run.py` (3절) 는 **실험 · 녹화 · 요약용**이다. 둘 다 노드 명령을 `int4/stack_cmds.py` 에서 읽으므로 같은 구성이 뜬다. 다른 점: `run.py` 는 `--slam` 기본이 `off`, robot2 라이다 기본이 `rtx` 이고, 10분 안에 4번 죽은 노드는 더 띄우지 않는다. launch 는 2초 뒤에 계속 다시 띄운다.

## 1. 필요한 것
Ubuntu 24.04, NVIDIA 그래픽카드 (RTX, 메모리 8 GB 이상. 실행 중 약 5.4 GB 사용), 인터넷 (로봇 · 병원 모델을 NVIDIA 서버에서 받는다).

| 무엇 | 설치 | 다른 곳에 있으면 (환경변수) |
|---|---|---|
| Isaac Sim 5.1 | NVIDIA 안내대로 `~/isaacsim` 에 푼다 (`~/isaacsim/python.sh` 가 있어야 한다) | `ISAACSIM_DIR` |
| ROS 2 Jazzy 와 꾸러미 | 아래 ① | (`/opt/ros/jazzy` 고정) |
| YOLO 용 파이썬 | 아래 ② | `YOLO_PY` |
| Node 20 이상 | `node --version` 으로 확인 | |

```bash
# ① ROS 꾸러미 (ROS 2 Jazzy 저장소가 등록되어 있어야 한다)
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
     ros-jazzy-rosbridge-suite python3-colcon-common-extensions python3-opencv python3-pil python3-venv tmux ffmpeg

# ② YOLO 용 파이썬. 시스템 파이썬 3.12 로 만들어야 rclpy 를 함께 쓸 수 있다. numpy 는 2 보다 낮아야 한다
python3 -m venv ~/yolo_venv
~/yolo_venv/bin/python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/yolo_venv/bin/python -m pip install ultralytics pyyaml "numpy<2" "opencv-python<4.12"
```
저장소에 이미 있는 것 (따로 받지 않는다): 걷기 정책 (mixed_74k), 병원 재난 씬, 기본 YOLO 가중치 `yolo11n.pt`.

`ROS_DOMAIN_ID` 는 팀과 겹치지 않는 값을 쓴다 (기본 77).

## 2. 받기와 빌드 (처음 한 번)
아래 명령은 모두 **저장소 맨 위 폴더**에서 실행한다. 폴더 이름과 위치는 아무 곳이나 된다.
```bash
git clone -b feature/int4-people https://github.com/qownsdud/ares.git ares-int4 && cd ares-int4
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
cd ui_web && npm ci && npm run build && cd ..
```

## 3. run.py 로 실행 (실험 · 녹화 · 요약용)
긴 작업이라 tmux 안에서 한다. 아래 한 줄이 시뮬레이터 · 노드 · 관제 · 웹을 모두 띄우고, 죽은 것이 있으면 다시 띄운다.
```bash
tmux new -s int4
export ROS_DOMAIN_ID=77
python3 int4/run.py --log ~/ares_logs/int4/run1 --stack full \
    --sim "--headless --lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```
1. `~/ares_logs/int4/run1/up` 파일이 생기면 다 뜬 것 (보통 1분, 처음에는 재질 컴파일로 4분쯤).
2. 브라우저에서 `http://localhost:5175` → **출동**. 첫 지도가 와야 눌린다 (출동 조건에 표시). 막 켠 직후에는 "출동 불가 — 준비 안 됨" 이 뜰 수 있다. 10초쯤 뒤 다시 누른다.
3. 후보 창이 뜨면 **지원 / 취소**. 15초 동안 안 누르면 자동 지원.
4. 끄기: tmux 에서 `Ctrl+C` (모두 함께 꺼진다).

`--people` 은 `x,y,방향(도)` 을 `;` 로 잇는다. 첫 값이 음수일 수 있으니 `--people=` 처럼 등호를 붙인다.

| 자주 쓰는 인자 | 뜻 |
|---|---|
| `--stack sim` / `explore` / `full` | 시뮬레이터만 / 탐색까지 / 관제 · 웹까지 |
| `--slam shadow` | slam_toolbox 를 옆에서 돌려 비교만 한다 (기본 `off`). 지도 `/slam/map`, TF `/slam/tf`. 탐색에는 영향이 없고 RTF 가 약 0.05 낮아진다 |
| `--slam on` | slam_toolbox 의 지도와 위치로 실제 주행한다 ([결과](int4/slam_records/E14_slam_on/README.md)). 탐색기 · Nav2 · 웹은 SLAM 지도 + 깊이 장애물을 합친 지도를 쓴다 |
| `--sim "--lidar1 rtx ..."` | robot1 라이다를 test1 원래 것 (RTX) 으로. 기본은 광선 라이다 `ray` ([이유](int4/slam_records/E13_lidar1_full/README.md)) |
| `--yolo finetuned --imgsz 640` | 미세조정 가중치로 사람을 찾는다. 누운 사람에게 필요하다 ([비교](int4/slam_records/E16_people_yolo/README.md)). 파일은 아래처럼 따로 받는다 |
| `--sim "--people=0.0,0.8,90;5.5,3.2,0,side"` | 네 번째 값은 자세: `stand` (기본), `side` (옆으로 누움), `prone` (엎드림). 누운 사람의 x, y 는 발 자리 |
| `--only sim,filter,people` | 이 이름들만 띄운다 (PC 를 나눌 때) ([MULTI_PC.md](int4/MULTI_PC.md)) |
| `--side fov120` / `turn` / `head` | 옆 사람 지나침 줄이기: 120도 카메라 (추천) / 멈춰서 돌아보기 / 머리 카메라 (RTF 0.74, 쓰지 않는다). 기본 `off` ([비교](int4/slam_records/E25_side/README.md)) |
| `--wall-mode one_side --wall-side left` | 한쪽 벽만 따라가기. 기본 `both` ([비교](int4/slam_records/E26_wall/README.md)) |
| `--seed 3` | 무작위 배치. 배치를 보기만 하려면 `python3 int4/scenario.py 3` ([10번 결과](int4/slam_records/E27_seeds/README.md)) |
| `INT4_SUPPLY_ESCAPE=1` | 갇힌 보급로봇을 빼내고 다시 보낸다 (환경 변수, 기본 끔, 켜는 것을 권함) |
| `INT4_NAV_GUARD=1` | 켜지다 멈춘 Nav2 를 15초 뒤 대신 켠다 (환경 변수, 기본 끔, 켜는 것을 권함) |
| `INT4_DEPTH_LOG=1` | 사람을 본 화면 · 깊이를 `<log>/depth/` 에 남긴다 (한 주행에 약 10 ~ 30 MB) |
| `--max-vx 1.0` | robot1 탐색 속도 한도 [m/s] |
| `--time-limit 600.0` | 임무 제한 시간 [s] (원본 180) |
| `--sim "--lidar2 rtx"` | robot2 도 RTX 라이다 (RTF 가 0.76 으로 내려간다) |
| `--sim "--view robot1\|robot2\|both\|fix:..."` | 녹화 카메라 |
| `--sim "--state-topics ..."` | `/robot1/joint_states`, `/robot1/imu`, `/robot1/ground_truth` 도 낸다 ([설명](int4/slam_records/E21_state_topics/README.md)) |
| `INT4_BOUNDS=-11.5,9.0,-2.2,9.5` | 탐색 범위 x최소,x최대,y최소,y최대 |

미세조정 가중치 받기 (커밋하지 않는다):
```bash
git fetch origin test1 && mkdir -p isaacpjt/models
git show origin/test1:isaacpjt/models/go2_person_yolo11n.pt > isaacpjt/models/go2_person_yolo11n.pt
sha256sum isaacpjt/models/go2_person_yolo11n.pt      # fae2238003f6aa6b522c3c5fc696cb7a6347426a1f634cc498e3989e9e2994f6
```

### 시험 · 녹화 도구 (`int4/tools/`)
| 파일 | 하는 일 |
|---|---|
| `walk_test.py` | 두 로봇에 다른 명령을 줘서 따로 걷는지 잰다 (`--stack sim`) |
| `explore_goal.py 240 60` | 관제 없이 탐색만 (60초에 멈췄다 재개) |
| `nav_goals.py "2.0,-1.5;-4.5,-1.5"` | robot2 이동 시험 |
| `ghost_check.py <run>/trace.csv` | robot1 이 지나간 자리가 robot2 지도에 벽으로 남았는지 |
| `web_driver.mjs`, `map_film.py`, `compose.py` | 웹 · 지도를 화면 없이 찍고 Isaac 영상과 나란히 붙인다 |
| `slam_live.py` | 실행 중에 SLAM 위치 오차를 2초마다 보여 준다 (`--slam shadow` 일 때) |
| `slam_eval.py <run>` | `--slam shadow` 일 때 SLAM 위치를 정답과 비교해 기록 ([결과](int4/SLAM_LOG.md)) |
| `rtabmap_shadow.sh` | 팀원 RTAB-Map 설정을 기록 재생으로 비교 (`ros-jazzy-rtabmap-ros` 필요) |
| `summary.py`, `perf_log.py` | 결과 표, RTF · GPU · CPU |

Isaac 녹화는 화면 캡처가 아니라 뷰포트 렌더다: `<run>/rec.ctl` 에 저장할 mp4 경로를 쓰면 시작, 파일을 지우면 끝.

## 4. 구성
원본은 고치지 않았다. test1 스크립트는 불러와서 상속하고, 관제 · 웹은 main 것 그대로다.
| 파일 | 역할 |
|---|---|
| `int4/sim_2robots.py` | test1 `run_go2_hospital_mapping.py` 를 불러와 로봇 2대. 걷다가 명령이 0 이 되면 몸이 멈출 때까지 정책이 걷게 둔다 |
| `int4/t1_nodes.py` | test1 매퍼 · 전역 플래너 · DWA · YOLO + 일시정지, 카메라로 안 본 곳 순찰 |
| `int4/robot_filter.py` | 매퍼 입력에서 robot2 (반경 0.5 m) 와 바닥에 닿은 라이다 점 제거 |
| `int4/clean_map.py` | 지도의 외톨이 벽 점 제거 |
| `int4/mission_bridge.py` | 관제 ↔ 탐색기 · Nav2 · 탐지를 잇는 어댑터 |
| `int4/nav.launch.py`, `config/` | 로봇별 Nav2, 관제, rosbridge |
| `int4/config/mission_int4.yaml` | 원본 `mission.yaml` 의 시험용 사본 (바꾼 줄에 `[int4]`) |
| `int4/run.py` | 전체 실행 · 감시 (실험 · 녹화용) |
| `int4/stack_cmds.py` | 노드별 명령과 인자. `run.py` 와 launch 가 함께 읽는다 |
| `src/ares_bringup/`, `int4/stack_launch.py`, `int4/group.py` | launch 파일 셋, 그 본체, 묶음째 켜고 끄기 |

### 토픽
| 토픽 | 내는 쪽 → 받는 쪽 |
|---|---|
| `/clock` | 시뮬레이터 (하나) → 전부 |
| `/robotN/odom`, `/robotN/scan` | 시뮬레이터 → 필터, Nav2, 관제, 웹 |
| `/robot1/camera/image_raw`, `.../depth/image_raw`, `.../camera_info` | 시뮬레이터 (robot1 만) → YOLO, 매퍼, DWA |
| `/robot1/scan_map`, `/robot1/depth_map` | 필터 → 매퍼 |
| `/robotN/scan_nav` | 필터 → Nav2 (안 맞은 빔 -1 → inf) |
| `/map` | 매퍼 → 플래너, 어댑터 |
| `/map_web` (1 Hz), `/map_ui` (바뀔 때, 5초 간격) | 어댑터 → Nav2 · 관제, 웹 (rosbridge 에서 `/map` 으로 보인다) |
| `/robot1/cmd_vel_explore`, `/robot1/cmd_vel_nav` | DWA, Nav2 → 어댑터 → `/robot1/cmd_vel` |
| `/robot2/cmd_vel` | Nav2 → 시뮬레이터 |
| `/robot1/explore_enable`, `/planner/explore_done` | 어댑터 → 플래너 · DWA, 플래너 → 어댑터 |
| `/detected_people` → `/victim/candidate` | YOLO → 어댑터 → 관제 |
| `/robotN/navigate` (액션) | 관제 → 어댑터 → `/robotN/nav2_navigate` |

### TF (모든 프레임의 부모는 하나)
| 부모 → 자식 | 내는 쪽 |
|---|---|
| `map` → `robot1/odom` | test1 매퍼 (고정, 0) |
| `map` → `robot2/odom` | `nav.launch.py` (고정, 0) |
| `robotN/odom` → `robotN/base` | 시뮬레이터 (시뮬 시간 47 Hz) |
| `robotN/base` → `robotN/lidar`, `robot1/base` → `robot1/FrontCamera` | 시뮬레이터 (고정) |

![TF 트리](int4/tf_tree.png)

### 탐색을 시작 · 멈춤하는 방법
관제는 좌표만 보낼 수 있어서 약속한 가짜 좌표를 쓴다: `(-50, -50)` = 탐색 시작 (1 m 움직이면 성공), `(-51, -51)` = 탐색기가 다 돌았다고 할 때까지.
관제가 목표를 취소하면 어댑터가 속도를 막고 정지시킨다. 다시 목표가 오면 이어서 탐색한다.

## 5. 알려진 문제
- 위치는 시뮬레이터 정답이다 (맨 위 설명). 실제 로봇에 그대로 쓸 수 없다.
- 휠체어를 사람으로 잘못 잡는 일이 있다 (최종 4번 중 1번). 웹에서 [취소] 로 거른다.
- robot1 이 좁은 구석에서 잔해에 걸리면 10초 뒤 스스로 빼낸다. 그만큼 늦어진다.
- 두 로봇이 좁은 통로에서 만나면 관제가 최대 15초씩 세운다.
- 씬이 먼 벽을 지워 건물 밖이 빈 땅으로 보인다. `INT4_BOUNDS` 는 이 씬에만 맞는 값이다.
- RTF 는 약 0.87 (RTX 5080 Laptop GPU, 녹화 끔. 녹화하면 0.85). GPU 메모리 5.4 GB.
- 창 없이 (`--headless`) 만 시험했다. RViz 는 이 노트북에 없어 시험하지 않았다.

## 6. 결과와 영상
결과 표와 고친 문제는 [12/12 밤](NIGHT_LOG.md), [12/13 밤](int4/NIGHT_LOG_1213.md).

개인 저장소 Release (비공개, 로그인 필요): https://github.com/YunYeong89/rokey-project2-test/releases/tag/int4-night-20261212

| 파일 | 내용 |
|---|---|
| [01_baseline_1robot.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/01_baseline_1robot.mp4) | test1 그대로 로봇 1대 (1분 40초) |
| [02_two_robots_walk.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/02_two_robots_walk.mp4) | 로봇 2대가 서로 다른 명령으로 걷기 |
| [03_robot1_explore_map.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/03_robot1_explore_map.mp4) | robot1 자율 탐색 + 만들어지는 지도 |
| [04_robot2_nav2_on_map.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/04_robot2_nav2_on_map.mp4) | robot1 이 만드는 지도로 robot2 이동 (목표 4곳) |
| [05_full_scenario_run8.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run8.mp4) | 전체 시나리오, 처음 배치: Isaac + 웹 |
| [05_full_scenario_run7.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run7.mp4) | 전체 시나리오, 배치 4 (가장 빠름, 238초) |
| [05_full_scenario_run6.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run6.mp4) | 전체 시나리오, 배치 3 |
| [05_full_scenario_run5d.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/05_full_scenario_run5d.mp4) | 전체 시나리오, 배치 2 (휠체어를 잘못 잡은 것 1건 포함) |
| [06_problem_fall_on_stop.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_fall_on_stop.mp4) | 문제: 걷다 멈출 때 넘어짐 |
| [06_problem_goal_in_narrow_gap.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_goal_in_narrow_gap.mp4) | 문제: 정차 위치가 가구 틈이라 지원 실패 (2배속) |
| [06_problem_stuck_on_debris.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_stuck_on_debris.mp4) | 문제: 서쪽 구석 잔해에 끼임 (2배속) |
| [06_problem_phantom_wall.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/06_problem_phantom_wall.mp4) | 문제: 가짜 벽이 통로를 막음 (3배속) |
| [web_candidate.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/web_candidate.png) | 웹: 후보 창 |
| [web_map_end.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/web_map_end.png) | 웹: 임무 완료 화면 지도 |
| [tf_tree.png](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night-20261212/tf_tree.png) | TF 트리 |

## SLAM 을 더한 전체 실행 (창 모드, 녹화 없음)

```bash
export ROS_DOMAIN_ID=77 && L=~/ares_logs/int4slam/live_$(date +%H%M) && mkdir -p $L && python3 int4/run.py --log $L --note $L/restarts.md --stack full --slam shadow --sim "--lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```

웹 http://localhost:5175 의 지도 칸 오른쪽 아래 [주행 지도 | SLAM 지도] 로 바꾼다. http://localhost:5175/?map=slam 이면 SLAM 지도로 시작한다. 끄기는 같은 창에서 Ctrl+C.
