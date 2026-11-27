# packing_motion

LLM 담기 계획(JSON, `packing_planning`의 v1/v2 출력)을 Doosan M0609 + OnRobot RG2로 실행하는 ROS 2 패키지.
MoveIt 2로 충돌을 피해 경로를 계획하며, MoveIt을 쓸 수 없을 때는 DRL(`movel`)로 실행할 수도 있다.

- 환경: Ubuntu 24.04, ROS 2 Jazzy, doosan-robot2 (jazzy), RG2 (Modbus TCP, `vision_project.onrobot.RG`)
- 서비스 타입은 `packing_motion_interfaces/srv/ExecutePackingPlan` 이다. ament_python 패키지는 srv를 만들 수 없어서 별도 패키지로 분리했다.

```
packing_motion/
├── config/packing.yaml        모든 수치 (봉투 위치·크기, 그리퍼, 속도, backend, dry_run)
├── launch/executor.launch.py, view.launch.py (packing 전용 RViz)
├── rviz/packing.rviz
├── packing_motion/
│   ├── geometry.py            ROS 없음: 계획 읽기 → 목표 TCP 자세, 충돌 상자, posx 변환, validate_plan
│   ├── scene.py               Planning Scene: 봉투 바닥·벽, 그리퍼 상자, held_* attach/detach, placed_*
│   ├── backends.py            MoveItBackend / DrlBackend (같은 인터페이스), RG2·mock 그리퍼
│   ├── executor_node.py       /execute_packing_plan, /packing_status
│   ├── markers.py             /packing_markers (MarkerArray)
│   └── send_plan.py           CLI: 계획 파일 → 서비스 호출
└── test/test_geometry.py, test/data/example_plan.json (상품 4개, 2층 1개)
```

## 동작

상품을 `sequence` 순서대로 하나씩 처리한다.

1. `pick_item(item_id)`: **지금은 stub**이라 이미 잡은 상태라고 가정한다. TODO로 `/get_grasp_positions`와 `vision_project/pick.py`의 집기 로직을 연결해야 한다.
2. 잡은 상품 상자를 `link_6`에 attach 한다 (`held_<item_id>`).
3. **above**로 `move_free` 한다.
   - 목표는 직전 관절값에 가장 가까운 충돌 없는 IK 해이고, OMPL로 계획한다.
   - IK가 실패하면 자세 목표로 계획하는데, 이 경우 OMPL이 해를 무작위로 골라 팔 자세가 크게 바뀔 수 있다.
4. **place**로 `move_linear` 한다. Cartesian path로 계획하며, 계획된 비율이 0.95 미만이면 실패로 처리한다.
5. 그리퍼를 연다 (`RG.open_gripper`). 동작이 끝날 때까지 기다리고, 안전 회로가 작동하거나 시간이 초과되면 실패로 처리한다.
6. detach 하고, 그 자리에 `placed_<item_id>` 충돌 상자를 추가한다.
7. **above**로 `move_linear` 한다.

목표 자세 계산 (봉투 좌표 → base 좌표: `origin + Rz(bag_yaw)·p`):
- place TCP 높이 = 상품 윗면 − `grip_from_top_mm` + `drop_gap_mm`
- above = place + max(`approach_mm`, 잡은 상품 바닥이 봉투 벽 윗면 + `above_wall_clearance_mm` 위에 오는 높이)
  - 설계 초안의 `above = place + approach`에서 바꾼 부분이다. above가 벽보다 낮으면 자유 이동이 벽 사이로 들어가야 해서 가상 로봇에서 계획이 실패했다.
  - 그래서 봉투 안으로는 항상 직선 이동으로만 들어간다.
- 자세 = `Rz(bag_yaw + yaw_deg) · tcp_down_rpy_deg`
- MoveIt은 `link_6`(플랜지)로 계획하므로 `tcp_offset_mm`(플랜지 → 손가락 끝)를 빼서 바꾼다. 가상 로봇에서 `link_6`의 위치·축이 두산 posx(TCP 미설정)와 같은 것을 확인했다 (오차 0.5 mm 이내).

### 실패 처리
- 한 단계라도 실패하면 그 상품에서 멈추고 실패를 보고한다. 이후 상품은 실행하지 않는다.
- place 쪽으로 내려간 뒤 열기 전에 실패하면 above로 직선 복귀한다 (`recover_above`). 그리퍼는 열지 않는다.
- 각 이동은 끝난 것을 확인한 뒤에만 다음 명령을 보낸다. 실행 완료 후 관절이 `settle_tolerance_deg` 안으로 들어올 때까지 기다리는데, 기다리지 않으면 move_group이 다음 궤적을 "start point deviates"로 거부한다.

### 실행 전 검사 (`validate_plan`)
다음 중 하나라도 걸리면 로봇을 움직이지 않고 이유 목록을 돌려준다.
- status가 `planned`/`feasible`인지
- sequence가 1부터 연속인지, item_id가 중복되지 않는지
- `supported_by` 상품이 먼저 담기는지, 2층 이상인데 `supported_by`가 비어 있지 않은지
- 외접 상자가 `allowed_region_mm` 안에 있는지
- 상품 높이가 `grip_from_top_mm`보다 큰지
- **place 순간 그리퍼 몸통 상자가 봉투 벽 안에 들어가는지**
  - LLM 프롬프트의 `gripper_clearance_mm`(10 mm)은 상품 사이 여유일 뿐, 그리퍼 몸통(기본 120 mm 폭)이 벽에 닿는지는 보지 않는다.
  - 저장된 v2 실험 3 계획도 이 검사와 영역 검사에서 거부된다.

### 계획 JSON
- 실험 기록 파일(`experiment_*.json`)을 그대로 주면 그 안의 `plan`을 쓴다.
- v1은 step의 `assumed_dimensions_mm`, v2는 `item_properties[].dimensions_mm`을 치수로 읽는다.
- `default_orientation: flat`인 봉지는 치수가 이미 flat 기준이므로 flat이어도 depth↔height를 바꾸지 않는다.
- 좌표 원점은 allowed_region의 (x_min, y_min, 바닥)이다 (v2 프롬프트 기준).
  - **v1 결과는 원점이 봉투 안쪽 모서리이고 allowed_region이 x 10~310이라 10 mm 어긋난다.**
  - v1 계획을 쓰려면 `wall_clearance_mm`을 0으로 하고 `allowed_region_mm`을 v1 값으로 바꿔야 한다.

## 빌드

`vision_project`(package 브랜치)와 같은 워크스페이스에 둔다.

```bash
mkdir -p ~/cobot2_ws/src && cd ~/cobot2_ws/src
git -C <repo> worktree add ~/cobot2_ws/src/vision_project package   # 또는 package 브랜치를 따로 clone
ln -s <repo>/packing_motion <repo>/packing_motion_interfaces .
cd ~/cobot2_ws
source /opt/ros/jazzy/setup.bash && source <doosan ws>/install/setup.bash
colcon build --symlink-install --packages-select packing_motion_interfaces vision_project packing_motion
source install/setup.bash
```

- 호스트에 `pymodbus<3.7`이 필요하다 (`RG`가 `slave=` 인자를 쓴다).
- 시험한 환경은 pymodbus 3.6.9이다.

## 실행

### 1. 로봇 + MoveIt
`name:=dsr01`이 필요하다. 이 인자가 있어야 `move_group`과 DRL 서비스가 `/dsr01/...`에 뜨고, `packing.yaml`의 `robot.namespace`도 이 값을 쓴다.

```bash
# 가상 로봇 (에뮬레이터 docker 이미지 doosanrobot/dsr_emulator 사용)
ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py mode:=virtual model:=m0609 host:=127.0.0.1 name:=dsr01
# 실제 로봇
ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py mode:=real model:=m0609 host:=<로봇 IP> name:=dsr01
```

**컨트롤러 버전 조건**
- doosan-robot2 README(“Launch with MoveIt2”)에는 "MoveIt2 requires Controller Version 2.12 or higher"라고 적혀 있다.
- 3.x 컨트롤러 기준(3.4 이상)은 저장소 문서에서 확인하지 못했고, 프로젝트 요구사항에 따른 값이다. 두산 매뉴얼에서 다시 확인할 것.
- 3.x 컨트롤러는 doosan-robot2를 `colcon build --cmake-args -DDRCF_VER=3`으로 빌드해야 한다.
- 버전 확인: bringup 로그의 `[dsr_hw_interface2]: DRCF version = GF03020000` 줄을 본다 (`GF03020000` = 3.2.0). 티치 펜던트의 시스템 정보(소프트웨어 버전) 화면에서도 확인한다.
  - 이번에 시험한 에뮬레이터는 3.2(GF03020000)였고, 가상 모드에서는 MoveIt이 동작했다. 실물 컨트롤러는 위 조건을 따로 확인할 것.

### 2. 실행 노드

```bash
ros2 launch packing_motion executor.launch.py dry_run:=true                       # 계획·표시만
ros2 launch packing_motion executor.launch.py dry_run:=false gripper_mock:=true   # 가상 로봇: 궤적 실행, 그리퍼 mock
ros2 launch packing_motion executor.launch.py config:=/path/to/packing.yaml backend:=drl
```

- 인자를 비우면 config 파일 값을 쓴다.
- 화면은 `ros2 launch packing_motion view.launch.py`(packing 전용 RViz)로 본다.
  - bringup이 띄우는 RViz는 `name:=dsr01`이어도 네임스페이스가 빈 설정을 써서 `/dsr01`의 Planning Scene·계획 경로가 보이지 않는다 (doosan-robot2 start.launch.py가 임시 설정 대신 원본을 넘김).
  - 이 창에는 로봇·봉투·잡은/놓은 상품(PlanningScene), 계획 경로, `/packing_markers`가 들어 있다.
  - 봉투(흰 선), allowed_region(파란 선), 상품 상자(번호 라벨)가 보인다. 상자 색은 회색 = 계획, 노랑 = 진행 중, 초록 = 완료, 빨강 = 실패다.
  - above/place TCP 축은 빨강 x, 초록 y, 파랑 z(접근 방향)다.
- dry_run 궤적은 MotionPlanning 디스플레이의 계획 경로(`/dsr01/display_planned_path`)로도 보인다.

### 3. 계획 보내기

```bash
ros2 run packing_motion send_plan $(ros2 pkg prefix packing_motion)/share/packing_motion/test/data/example_plan.json
ros2 topic echo /packing_status     # {"sequence", "item_id", "step", "ok", "message"}
# 직접 호출
ros2 service call /execute_packing_plan packing_motion_interfaces/srv/ExecutePackingPlan "{plan_json: '$(cat plan.json)'}"
```

## 현장 보정

### 봉투 원점 `bag.origin_base_mm`, `bag.yaw_deg`
1. 실제 TCP(손가락 끝)를 컨트롤러에 설정한다. 이 값이 `grip.tcp_offset_mm`와 같아야 한다.
2. 직접 교시로 TCP를 **allowed_region의 (x_min, y_min) 모서리 바닥**에 댄다. 봉투 안쪽 모서리에서 x, y로 `wall_clearance_mm`만큼 안쪽 지점이다.
3. 그 상태에서 `get_current_posx()`(DRL), 또는 `ros2 service call /dsr01/dsr_controller2/aux_control/get_current_posx dsr_msgs2/srv/GetCurrentPosx "{ref: 0}"` 값의 x, y, z(mm)를 `origin_base_mm`에 넣는다.
4. 같은 바닥 높이에서 봉투 x축 방향으로 한 점을 더 잰다. `yaw_deg = atan2(Δy, Δx)`로 계산한다.

- 기본값 `[300, -120, 20]`은 가상 로봇에서 예시 계획의 모든 목표에 IK가 풀리는 위치일 뿐이다.
- x 400 mm에서는 봉투 안쪽 끝 above가 M0609 팔 길이를 넘는다.
- 봉투를 옮기면 dry_run으로 도달 가능 여부부터 확인한다.

### 그리퍼 자세 `grip.tcp_down_rpy_deg`
1. `dry_run:=true`로 예시 계획을 보낸다.
2. RViz에서 place TCP의 **파란 화살표(툴 z)가 아래**를 향하는지 확인한다.
3. 빨강/초록 축 중 손가락이 벌어지는 축이 봉투 x축(LLM `grip_axis: x`)과 평행한지 확인한다. 아니면 yaw(세 번째 값)를 90 바꾼다.

실제 손가락 방향은 저속 수동 이동으로 한 번 확인한다.

### 그리퍼 치수 `tcp_offset_mm`, `gripper_box_mm`, `gripper_offset_mm`
- 셋 다 실측 전 값이다.
- 상자는 그리퍼 몸통만 덮도록 손가락 끝 50 mm를 비워 두었다. 손가락이 잡은 상품과 겹쳐 충돌로 잡히는 것을 피하기 위해서다.
- 실측 후 dry_run으로 다시 확인한다.

## 시험

```bash
cd packing_motion && python3 -m pytest test/test_geometry.py   # ROS 없이 30개
```

가상 로봇(M0609 에뮬레이터)에서 예시 계획(콜라, 스팸, 스팸 위 2층 참치캔, 쫄병스낵)을 시험한 결과:

| 시험 | 결과 |
|---|---|
| dry_run=true (3회) | 4개 모두 계획 성공. 모든 자유 이동이 IK 관절 목표, 모든 직선 이동이 Cartesian 100%. 로봇 관절은 0°에서 움직이지 않음. Planning Scene에 봉투·placed_* 4개, 마커 발행 확인 |
| dry_run=false, gripper_mock=true | 4개 모두 실행 성공, 각 동작 후 관절 오차 0.14° 이내. 마지막 above에서 posx와 목표 차이 0.6 mm, 0.03° |
| 실제 LLM v2 계획 | 영역 이탈, 그리퍼-벽, 잡기 높이 이유로 실행 전 거부 |

- DrlBackend는 dry_run 경로만 확인했다. 실제 `movel` 실행은 시험하지 않았다.
- RG2 Modbus는 시험하지 않았다 (가상 로봇에서는 mock).

## 실물에서 처음 돌릴 때

1. 주변을 비우고, **비상정지 버튼을 손에 쥔 사람**을 한 명 둔다. 로봇 작업 반경에 사람이 없게 한다.
2. 보정값을 적용한다.
   - `bag.origin_base_mm`, `bag.yaw_deg`, `grip.tcp_offset_mm`, 그리퍼 상자를 실측값으로 바꾼다.
   - 컨트롤러 TCP를 설정한다.
3. `motion.velocity_scale`, `motion.acceleration_scale`을 **0.1**로 낮춘다 (DRL이면 `drl.velocity_mm_s`도 낮춘다).
4. `dry_run:=true`로 먼저 보내고, RViz에서 확인한다.
   - 봉투 마커가 실제 봉투와 겹치는지
   - TCP 축이 맞는지
   - 계획 경로에 큰 관절 회전(팔 뒤집힘)이 없는지
5. 빈 봉투, 그리퍼에 상품 없이 상품 1개짜리 계획으로 `dry_run:=false gripper_mock:=true`를 실행한다.
   - 그리퍼 대신 TCP 높이만 확인한다.
   - place 높이에서 손가락 끝과 봉투 바닥 거리가 계획(상품 높이 − grip_from_top + drop_gap)과 맞는지 본다.
6. `gripper_mock:=false`로 실제 상품 1개를 시험한 뒤에 여러 개로 늘린다.
7. 매 실행 전 `/packing_status`와 실행 노드 로그를 보고, 이상하면 비상정지 → 원인 확인 후 재시작한다.
