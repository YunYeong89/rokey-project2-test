# PC 두 대로 나눠 돌리기 (준비)
> **실제 PC 두 대로는 아직 해 보지 않았다.** 한 PC 에서 두 묶음으로 따로 띄워 전체 임무가 되는 것과, PC 사이를 넘을 양을 잰 것까지다.
> 네트워크 · DDS 설정은 바꾸지 않았다.

## launch 로 켜기
두 노트북 모두 같은 커밋을 빌드하고, 저장소 맨 위 폴더에서 `source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=77` 을 한 뒤:
```bash
ros2 launch ares_bringup robot_sim.launch.py          # GPU 노트북
ros2 launch ares_bringup control_center.launch.py     # 관제 노트북. 여기서 http://localhost:5175 → 출동
```
- `slam:=`, `time_limit:=` 는 두 노트북에 같은 값을 준다. `people:=`, `yolo:=`, `headless:=`, `lidar1:=` 는 GPU 노트북에만 쓰인다. 인자 표는 [RUN_INT4.md](../RUN_INT4.md).
- 켤 때 `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` 을 화면에 보여 주고, `ROS_LOCALHOST_ONLY` 가 켜져 있으면 경고한다 (값은 바꾸지 않는다). 두 노트북의 값이 같은지 본다.
- 끄기: 두 노트북에서 각각 `Ctrl+C` 한 번.

아래 `run.py --only` 방식은 실험 · 녹화 · 요약용이다. 나누는 구성은 같다.

## 추천 구성: 카메라를 쓰는 노드는 모두 A 에
| PC | 띄우는 것 | 필요한 것 |
|---|---|---|
| A (그래픽카드) | `sim,filter,mapper,controller,people` | Isaac Sim, ROS 2, YOLO 파이썬 |
| B (관제) | `planner,bridge,nav,slam,web` | ROS 2, Node. 그래픽카드 없어도 됨 |

```bash
# 두 PC 모두 같은 커밋을 받아 빌드한다. 인자도 똑같이 준다 (--only 만 다르다)
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# B 를 먼저 켜도 된다 (/clock 이 올 때까지 기다린다)
python3 int4/run.py --log ~/ares_logs/int4/pcB --stack full --slam on --only planner,bridge,nav,slam,web --sim "--headless --lidar2 ray"
# A
python3 int4/run.py --log ~/ares_logs/int4/pcA --stack full --slam on --only sim,filter,mapper,controller,people \
    --sim "--headless --lidar2 ray --people=0.0,0.8,90;5.5,3.2,180;-4.0,-0.5,90"
```
`--slam off` 이면 B 에서 `slam` 을 뺀다.

## PC 사이를 넘는 양 (전체 임무 중 40초, 받은 크기)
| 나누는 법 | 넘는 양 | 카메라 영상 |
|---|---|---|
| **추천**: A = sim, filter, mapper, controller, people | **1.7 MB/s (14 Mbit/s)** | 안 넘는다 (후보 사진만 0.43 MB/s) |
| A = sim, filter, people | 6.7 MB/s (54 Mbit/s) | 깊이 영상이 두 번 (원본 → DWA, 거른 것 → 매퍼) |
| A = sim 만 | 4.5 MB/s (36 Mbit/s) | RGB, 깊이 |

추천 구성에서 넘는 것:

| 토픽 | 방향 | 주기 [Hz] | MB/s |
|---|---|---|---|
| `/map_fused` (640 x 400 칸) | A → B | 4.0 | 1.03 |
| `/go2/person_detector/image_annotated` (후보 사진용) | A → B | 1.9 | 0.43 |
| `/map` (SLAM) | B → A | 1.0 | 0.09 |
| `/robot1/odom`, `/robot2/odom` | A → B | 42 | 0.03 씩 |
| `/robot1/scan_slam`, `/robotN/scan_nav` | A → B | 8.3 | 0.06 합 |
| `/tf` | 양쪽 | 103 | 0.02 |
| `/explorer_path`, `/robotN/cmd_vel`, `/clock` | | 0.4 ~ 42 | 0.01 보다 작음 |

참고로 카메라 원본은 깊이 3.1 MB/s (10 Hz), RGB 1.3 MB/s (5.5 Hz) 다. `ros2 topic bw` 로도 3.2, 1.2 로 같았다. 시뮬이 실시간보다 느려 (RTF 0.85) 초당 값은 그만큼 작게 나온 것이다.
받는 노드가 여럿이면 DDS 가 같은 것을 여러 번 보낼 수 있어 실제 선에는 이보다 많이 흐를 수 있다. 특히 `/robotN/odom` 은 B 에 받는 노드가 6개다.

## 실제로 하기 전 확인할 것
- [ ] 두 PC 가 **같은 유선 망**에 있다. 무선은 큰 메시지 (지도 256 KB) 가 잘 끊긴다
- [ ] `ROS_DOMAIN_ID` 가 같다. `.bashrc` 에 다른 값이 있을 수 있으니 (이 PC 는 102) 실행하는 창에서 `echo $ROS_DOMAIN_ID` 로 본다
- [ ] `RMW_IMPLEMENTATION` 이 같다 (`rmw_fastrtps_cpp`. Isaac 쪽은 `run.py` 가 이 값으로 고정한다)
- [ ] `ROS_LOCALHOST_ONLY` 나 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 가 켜져 있지 않다
- [ ] 두 PC 모두 같은 커밋으로 `colcon build` 했다 (`ares_interfaces` 가 다르면 관제 토픽이 안 통한다)
- [ ] 방화벽: 두 PC 사이의 UDP 를 연다. 도메인 77 은 26650 ~ 26899 번과 멀티캐스트 239.255.0.1. 확인: A 에서 `ros2 multicast receive`, B 에서 `ros2 multicast send`
- [ ] 연결 확인: B 에서 `ros2 topic hz /clock` 이 A 와 비슷하게 (40 Hz 안팎) 나온다
- [ ] `/clock` 지연: 모든 노드가 시뮬 시각을 쓰므로 두 PC 의 시계를 맞출 필요는 없다. 대신 `/clock` 과 `/tf` 가 늦으면 안 된다. 매퍼는 그 시각의 위치를 0.3초까지만 기다리고 프레임을 버린다 → `mapper.log` 의 "버린 프레임" 이 빨리 늘면 망이 느린 것이다
- [ ] SLAM 이 B 에 있어 map → robot1/odom 이 B 에서 A 로 온다. 끊기면 A 의 매퍼 · DWA 가 멈춘다
- [ ] 웹: `vite preview` 는 그 PC 에서만 열린다. B 에서 브라우저를 켠다 (다른 PC 에서 보려면 `--host` 를 붙여 직접 띄우고 주소에 `?ws=ws://B의IP:9090`)
- [ ] 끄기: 두 PC 에서 각각 Ctrl+C. 한쪽만 다시 켜도 되는지는 시험하지 않았다

기록: [E19](slam_records/E19_two_sessions/README.md)
