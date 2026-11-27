# packing_motion

LLM 담기 계획(JSON, `packing_planning`의 v1/v2 출력)을 Doosan M0609 + OnRobot RG2로 실행하는 ROS 2 패키지.
MoveIt 2로 충돌을 피해 경로를 계획하며, MoveIt을 쓸 수 없을 때는 DRL(`movel`)로 실행할 수도 있다.

- 환경: Ubuntu 24.04, ROS 2 Jazzy, doosan-robot2 (jazzy), RG2 (Modbus TCP, `vision_project.onrobot.RG`)
- 서비스 타입은 `packing_motion_interfaces/srv/ExecutePackingPlan` 이다. ament_python 패키지는 srv를 만들 수 없어서 별도 패키지로 분리했다.

```
packing_motion/
├── config/packing.yaml        모든 수치 (봉투, 그리퍼 모델, 상품 모양·색, 속도, backend, dry_run)
├── launch/executor.launch.py, view.launch.py (packing 전용 RViz)
├── rviz/packing.rviz
├── meshes/                    rg2/ (onrobot-ros2, MIT), items/ (생성), README.md (출처·라이선스)
├── packing_motion/
│   ├── geometry.py            ROS 없음: 계획 읽기 → 목표 자세, 잡는 폭, 그리퍼-벽 검사, posx 변환, validate_plan
│   ├── gripper.py             ROS 없음: RG2 모델 (폭 ↔ 관절각, 부품 자세, 손가락 끝, 장착)
│   ├── item_shapes.py         ROS 없음: 상품 → 화면 모양·색, 충돌용 CYLINDER/BOX
│   ├── item_meshes.py         ROS 없음: 상품 메시 생성기 (make_item_meshes)
│   ├── shelf.py               ROS 없음: 선반 위 상품 배치, 위에서 집는 목표
│   ├── scene.py               Planning Scene: 봉투, RG2 메시 attach, held_* attach/detach, placed_*
│   ├── backends.py            MoveItBackend / DrlBackend (같은 인터페이스), RG2·mock 그리퍼
│   ├── executor_node.py       /execute_packing_plan, /packing_status
│   ├── markers.py             /packing_markers: 봉투, RG2, 상품 메시, 목표 자세
│   └── send_plan.py           CLI: 계획 파일 → 서비스 호출
└── test/ test_geometry.py, test_item_shapes.py, test_shelf.py, data/example_plan.json (상품 4개, 3층까지 쌓음)
```

## 동작

상품을 `sequence` 순서대로 하나씩 처리한다.

1. **선반에서 집기** (`shelf.enabled: true`, 기본):
   - 상품은 로봇 −Y 쪽 선반 윗면에 sequence 순서대로 한 줄로 놓여 있다고 가정한다 (`shelf.shelf_layout`).
     봉투에 놓일 때와 같은 방향으로 두므로 집을 때와 놓을 때 그리퍼-상품 관계가 같다.
   - `move_pick_above`(자유) → `move_pick`(직선) → `close_gripper`(RG2를 상품 폭 − `close_overtravel_mm`로, 잡힘 확인)
     → `gripper_closed`(모양) → `attach`(선반 상품 `shelf_<id>`를 지우고 `held_<id>`로 붙임) → `lift`(직선).
   - 들어 올리는 높이는 잡은 상품 바닥이 선반 위 가장 높은 상품보다 `lift_clearance_mm` 위다.
   - **위에서 집는다.** `vision_project/pick.py`는 −Y 방향 수평으로 옆에서 집는데, 그렇게 잡으면 봉투에 위에서 넣으려면 다시 잡아야 해서 이 흐름에 맞지 않는다.
   - TODO: 실제 상품 위치를 `/get_grasp_positions`(vision_project/detection.py) 결과로 바꿔야 한다. 지금은 선반 배치 계산값이다.
   - `shelf.enabled: false`면 이전처럼 `pick_item` stub(이미 잡은 상태)으로 시작한다.
2. 실제 그리퍼가 연결돼 있으면 그리퍼 모양을 `RG.get_width` 측정값으로 바꾼다.
3. **above**로 `move_free` 한다.
   - 목표는 직전 관절값에 가장 가까운 충돌 없는 IK 해이고, OMPL로 계획한다.
   - IK가 실패하면 자세 목표로 계획하는데, 이 경우 OMPL이 해를 무작위로 골라 팔 자세가 크게 바뀔 수 있다.
4. **place**로 `move_linear` 한다. Cartesian path로 계획하며, 계획된 비율이 0.95 미만이면 실패로 처리한다.
5. 그리퍼를 연다. `release_margin_mm`이 null이면 `RG.open_gripper`, 숫자면 `RG.move_gripper(상품 폭 + margin)`이다.
   - 동작이 끝날 때까지 기다리고, 안전 회로가 작동하거나 시간이 초과되면 실패로 처리한다.
   - 그리퍼 모양을 열린 폭으로 바꾼다 (`gripper_open`).
6. detach 하고, 그 자리에 `placed_<item_id>` 충돌 모양을 추가한다.
7. **above**로 `move_linear` 한다.

목표 자세 계산 (봉투 좌표 → base 좌표: `origin + Rz(bag_yaw)·p`):
- place TCP 높이 = 상품 윗면 − `grip_from_top_mm` + `drop_gap_mm`
- above = place + max(`approach_mm`, 잡은 상품 바닥이 봉투 벽 윗면 + `above_wall_clearance_mm` 위에 오는 높이)
  - 설계 초안의 `above = place + approach`에서 바꾼 부분이다. above가 벽보다 낮으면 자유 이동이 벽 사이로 들어가야 해서 가상 로봇에서 계획이 실패했다.
  - 그래서 봉투 안으로는 항상 직선 이동으로만 들어간다.
- 자세 = `Rz(bag_yaw + yaw_deg + grip_yaw) · tcp_down_rpy_deg`
  - `grip.grip_across: narrower`(기본)이면 상품의 좁은 수평 방향을 잡도록 depth < width일 때 `grip_yaw = 90`이다.
  - `width`면 설계 초안대로 `grip_yaw = 0`이다.
  - LLM 프롬프트는 `grip_axis: x`(손가락은 항상 봉투 x)로 여유를 잡지만, 설계 초안의 자세 규칙도 yaw 90 상품에서는 이 가정과 달랐다.
- **손가락 끝 보정**: RG2는 평행 링크라 벌림 폭에 따라 손가락 끝 높이가 바뀐다 (104 mm → 10 mm로 닫으면 약 43 mm 내려감).
  - `place_targets`는 손가락 끝 목표이다.
  - `motion_targets`는 그 상품을 잡은 폭에서 손가락 끝이 목표에 오도록 `link_6`를 정한 뒤, 그 `link_6`의 컨트롤러 TCP(`tcp_offset_mm`) 자세를 로봇에 보낸다. MoveIt은 다시 `link_6`로 바꾸고, DRL은 그대로 posx로 쓴다.
  - 가상 로봇에서 `link_6`의 위치·축이 두산 posx(TCP 미설정)와 같은 것을 확인했다 (오차 0.5 mm 이내).

### RG2 그리퍼 모델
- 메시와 관절 구조는 onrobot-ros2(MIT)를 따른다. 출처와 라이선스는 `meshes/README.md`에 정리했다.
- doosan-robot2 URDF는 고치지 않는다. Planning Scene에 `rg2_gripper`(충돌 메시 7개)를 `link_6`에 attached object로 붙이고, 화면은 `/packing_markers`의 RG2 메시(link_6 기준, `frame_locked`)로 그린다.
- 벌림 폭 → 관절각 → 부품 자세를 계산한다. 집기 전·놓은 뒤에는 `open_width_mm`, 잡은 뒤에는 `closed_width`(= 상품 폭 − squeeze, RG2 명령 폭과 같음) 모양이다.
- 장착: `gripper_model.mount_rpy_deg`, `mount_offset_mm`. `tcp_reference_width_mm`에서 손가락 끝이 `grip.tcp_offset_mm`과 0.5 mm 넘게 다르면 시작할 때 오류를 낸다. `mount_offset_mm: auto`로 두면 tcp_offset_mm에 맞춰 계산한다.
- 손가락이 잡은 상품에 닿아 있어도 같은 `link_6`에 붙은 물체끼리라 MoveIt이 충돌로 보지 않는다 (가상 로봇에서 확인).

### 음료 캔은 옆에서 잡기 (`grip.side_grip`)
- 음료 캔(`beverage_can`: 콜라·펩시·사이다·생수)은 선반과 봉투 모두에서 **그리퍼를 눕혀 옆에서** 잡는다. 참치캔은 위에서 잡는다.
- 잡는 높이는 캔 높이의 `height_ratio`(0.5)이고, 손가락 끝이 캔 중심축을 `depth_mm`(15) 지나도록 넣는다 (`pick.py` GRASP_DEPTH).
- 눕힌 RG2는 툴 축 아래로 39 mm 내려온다. 그래서 잡는 높이가 39 + 5 mm 이상이어야 하고, 그보다 낮은 캔은 옆으로 잡을 수 없다 (참치캔 40 mm).
- **다가가는 방향은 로봇-캔 방향에 수직(접선)이다.**
  - 로봇 쪽이나 바깥쪽으로 눕히면 손목이 로봇 몸체 가까이 와야 한다. 가상 로봇 IK로 재 보니 700~750 mm보다 가까우면 풀리지 않았고, 접선 방향은 350~650 mm에서 풀렸다.
  - 선반: 줄을 따라 +x(`shelf.side_approach_xy`)로, 다가가기 전 위치는 캔 앞 100 mm(`approach_mm`)이다. 왼쪽부터 집으므로 그리퍼 몸통은 이미 빈 자리 위에 있다.
  - 봉투: 두 접선 방향 중 먼저 놓은 상품에 그리퍼가 닿지 않는 쪽을 고른다 (`choose_side_directions`).
- 놓을 때는 위 잡기와 같다: 위에서 수직으로 내려 놓고, 위로 빠진다.
- 봉투는 비닐(바구니 없음)이라 옆면을 충돌 검사에서 뺐다 (`bag.soft_walls: true`). 눕힌 그리퍼가 봉투 옆면을 밀고 지나간다.

### 시작할 때 홈 자세로
- 실행을 시작하면 장면을 비우고, 로봇을 `motion.home_joints_deg`(`pick.py` HOME_J)로 보낸 뒤 선반 상품을 넣는다.
- 이전 실행이 선반 앞에서 멈췄을 때, 다시 넣은 선반 상품과 그리퍼가 겹쳐 첫 계획이 실패하던 문제를 막는다.
- 자유 이동 목표 IK는 **팔이 목표 쪽을 바라보는 해**(joint_1이 목표 방위각에서 90° 이내)를 먼저 고른다. 팔을 뒤로 넘긴 자세로 수평 접근하면 팔뚝(link_4)이 선반에 닿았다.

### 선반 `shelf`
- base 좌표 상자(`min_mm`~`max_mm`, 윗면 = `max_mm` z)로 근사한다. 다리와 아래 칸은 무시하고 윗면까지 꽉 찬 상자이다.
- Planning Scene에 `shelf`와 선반 위 상품 `shelf_<id>`를 넣는다. 화면에는 갈색 상자와 상품 메시가 보인다.
- 기본값 x −200~500, y −560~−330, 윗면 60 mm는 **임시값**이다. 예시 상품 4개와 열린 그리퍼 폭이 들어가고, 봉투와 겹치지 않게 정했다.
- 상품이 선반에 다 안 들어가면 실행 전에 거부한다.

### 상품 모양
- 화면(`/packing_markers`)은 `meshes/items/<style>.stl`을 상품 치수에 맞게 늘려 그리고, 상품별 색을 쓴다.
  - 모양은 config `items.products[상품 id]` → `items.shapes[계획 shape]` → 직육면체 순서로 고른다.
  - 상태별로 다르게 그린다: 계획 = 반투명, 잡은 상품 = 손가락 사이에서 로봇을 따라감, 놓은 상품 = 불투명, 실패 = 빨강.
- 충돌 검사(Planning Scene)는 원통 상품 = CYLINDER, 나머지 = 외접 BOX로 단순하게 쓴다.
  - 눌러 잡은 봉지는 상자 폭을 열린 손가락 간격 − `deformable_collision_clearance_mm`(6 mm)로 줄인다. 실제 봉지 폭 그대로 두면 열린 손가락이 상자 안에 박혀 빠져나오지도, 집으러 내려가지도 못한다. 2 mm였을 때는 실제 실행의 관절 오차로 손가락이 닿아 실패했다.
- 계획 검사(영역, 지지 순서 등)는 그대로 외접 직육면체 기준이다.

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
- **잡는 폭이 RG2 최대 벌림(메시 기준 104 mm) 안인지**
  - deformable 상품(봉지)은 `deformable_squeeze_mm`(기본 15 mm, 실측 전 가정)까지 눌러 잡을 수 있다고 본다.
- **place 순간 RG2 충돌 메시 전체가 봉투 벽 안에 들어가는지** (잡은 폭과 놓을 때 벌린 폭 둘 다)
  - LLM 프롬프트의 `gripper_clearance_mm`(10 mm)은 상품 사이 여유일 뿐, 그리퍼가 벽에 닿는지는 보지 않는다.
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

### 그리퍼 장착 `gripper_model.mount_offset_mm`, `grip.tcp_offset_mm`, `tcp_reference_width_mm`
- 기본값은 RG2를 플랜지에 바로 붙였을 때(오프셋 0)이다. 이때 60 mm 벌림에서 손가락 끝은 223.5 mm이다.
- 툴 체인저나 브래킷이 있으면 그 두께를 `mount_offset_mm` z에 넣는다. 컨트롤러 TCP를 잰 벌림 폭은 `tcp_reference_width_mm`, 그때의 손가락 끝은 `tcp_offset_mm`에 넣는다.
- 둘이 맞지 않으면 시작할 때 오류 메시지에 맞는 값이 나온다.
- 실물 RG2의 `get_width`가 메시 간격(손가락 안쪽 면)과 같은 기준인지는 확인하지 못했다. onrobot-ros2 공식 폭과는 8.7 mm 차이가 나므로, 잡은 상품 폭과 비교해 확인한다.

## 시험

```bash
cd packing_motion && python3 -m pytest test   # ROS 없이 64개 (geometry, RG2 모델, 상품 모양·메시, 선반)
```

현재 예시 계획(봉투 200×200×200): 콜라(오른쪽 바닥) → 스팸(왼쪽 바닥) → 스팸 위 참치캔 → 콜라와 참치캔 위에 걸친 쫄병스낵.
나중에 넣는 상품의 손가락이 먼저 넣은 상품 위로 지나가도록 순서를 정했고, 가상 로봇에서 선반 집기부터 담기까지 4개 모두 성공했다.
- 100×200×200 봉투에서는 RG2를 위에서 넣는 방식으로 4개가 들어가지 않았다. 과자 폭(115 mm)이 봉투보다 넓고, 손가락(벌리면 약 150 mm)이 옆 상품에 걸린다.

아래 표는 이전 봉투(320×260×250)에서의 시험 결과다:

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
   - `bag.origin_base_mm`, `bag.yaw_deg`, `grip.tcp_offset_mm`, `gripper_model.mount_offset_mm`, `deformable_squeeze_mm`를 실측값으로 바꾼다.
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
