# ~/test1 자율 탐색 코드 분석 (2026-12-12, 읽기만 함, 실행 안 함)

## 결론
- 그대로 붙일 수는 없다. Go2 탐색 노드는 지도 · 경로 · 주행을 모두 직접 하고 `/cmd_vel` 을 바로 낸다.
- **경계 (frontier) 찾기 부분만 떼어** 새 노드로 만들고, 이동은 관제 → /robot_task → /robot1/navigate 에 맡기는 것을 권한다.
- 입력은 깊이 카메라 대신 브리지가 이미 내는 `/robot1/scan` 을 쓴다. 카메라를 더하면 RTF 여유가 없다 (본 실행 17.9~19.5 ms, 한도 20 ms).
- 탐색을 붙여도 좁은 곳은 걷기 (skip-arc) 때문에 못 들어간다. 벽 여유 2 m 이상은 갈 수 있는 면적의 8 %, 1 m 이상은 54 %.

## 1. 파일
| 파일 (isaacpjt/scripts) | 종류 | 하는 일 |
|---|---|---|
| run_go2_hospital_mapping.py | Isaac 안 | Go2 1대. 앞 깊이 카메라, odom, TF 발행, /cmd_vel 로 걷기 (moe_cts 또는 run 정책) |
| lightweight_depth_mapper.py | ROS 노드 | 깊이 영상 → 2D 지도 /map. 시뮬레이터 정답 위치를 쓰므로 SLAM 이 아니다 |
| camera_map_explorer.py | ROS 노드 | 경계 찾기 + A* + 추종 + 깊이 회피를 한 노드에서 하고 /cmd_vel 발행 |
| launch_go2_light_map.sh | 실행 | 위 3개 + RViz (연속 지도 방식) |
| launch_go2_rtabmap_2d.sh | 실행 | 지도를 RTAB-Map 으로 만드는 방식 (멈춰서 찍고 이동) |
| run_nova_carter_hospital_mapping.py | Isaac 안 | Nova Carter (바퀴). RGB-D 카메라 + 3D 라이다 |
| nav2_frontier_explorer.py | ROS 노드 | 경계 찾기 → Nav2 navigate_to_pose 액션. cmd_vel 은 내지 않음 |
| camera_depth_to_costmap_cloud.py | ROS 노드 | 깊이 영상 → Nav2 장애물 점구름 |
| launch_nova_carter_rtabmap.sh | 실행 | RTAB-Map + Nav2 + 경계 탐색 |
| launch_nova_carter_slam.sh, nav2_hospital_patrol.py, hospital_zone_data.py | 실행 · ROS 노드 · 자료 | SLAM Toolbox + Nav2 로 정해 둔 구역 순찰 (자율 탐색 아님) |
| config/nova_carter_{nav2,slam,costmap,pointcloud_to_laserscan}.yaml | 설정 | Nova Carter 용 |

탐색 관련 새 파일 (camera_map_explorer, launch_go2_light_map, camera_depth_to_costmap_cloud 등) 은 아직 커밋되지 않은 작업본이다.

## 2. 입력과 출력
| | Go2: camera_map_explorer | Go2: lightweight_depth_mapper | Nova: nav2_frontier_explorer |
|---|---|---|---|
| 센서 | 깊이 카메라 | 깊이 카메라 | 직접 안 씀 (지도 · costmap 만) |
| 구독 | /map (OccupancyGrid), /go2/camera/depth/image_raw (Image 32FC1), /go2/camera/camera_info (CameraInfo) | 같은 깊이 · camera_info | /map, /global_costmap/costmap (OccupancyGrid) |
| 발행 | **/cmd_vel** (Twist, 30 Hz), /explorer_path (Path), /frontier_markers (MarkerArray) | /map (OccupancyGrid, 최대 5 Hz), 정적 TF map→world | /frontier_markers |
| 서비스 | /rtabmap/pause · resume 호출 (Empty). 연속 방식에서는 안 씀 | 없음 | map_saver_cli 실행 |
| 액션 | 없음 | 없음 | navigate_to_pose (NavigateToPose) 클라이언트 |
| TF | map → base, map → FrontCamera | world → FrontCamera, world → base | map → chassis_link |
| 다음 목표 | **밖으로 안 나감** (마커로만 보임) | - | Nav2 액션 목표 |
| 주행 | 직접 | - | Nav2 (/cmd_vel 은 velocity smoother 가 냄) |
| 끝 | 갈 경계가 없고 90 s 이상 지나면 지도 저장 | - | 경계 없음 5번 연속 |

Isaac (Go2): 깊이 · RGB · camera_info 는 설정상 약 12 Hz (50 Hz 의 1/4), 320x240, 아래로 18도. odom 은 world → base.
지도: Go2 = 깊이 → 자체 지도 또는 RTAB-Map. Nova = RTAB-Map (RGB-D + scan) 또는 SLAM Toolbox (scan).
목표 고르기: 빈칸 중 모르는 칸과 맞닿은 칸을 묶어 (Go2 6칸, Nova 8칸 이상) 가까운 묶음부터. 실패한 곳은 반경 1 m 제외.

결과 흔적: ares_maps 의 저장 지도 4장 (12-11) 의 빈칸 면적은 3~17 m2. 병원 전체를 탐색한 증거는 없다.
launch_go2_light_map.sh 방식은 마지막 저장 지도보다 나중에 고쳐졌고, 그 뒤 저장된 지도가 없다 (동작 여부 미확인).

## 3. Isaac 스크립트인가, ROS 노드인가
run_*_mapping.py 만 Isaac python 으로 돈다. 나머지는 시스템 Python 3.12 의 별도 ROS 노드라 떼어 쓸 수 있다. ROS 패키지가 아니라 낱개 스크립트다.

## 4. 붙이는 방법
### 그대로 쓰면 부딪히는 것
1. `/map` 을 관제의 map_server 도 낸다 → 지도 두 개가 번갈아 들어와 경로 계획이 깨진다.
2. `/cmd_vel` 직접 발행 → robot1/cmd_vel 로 바꾸면 path_follower 와 두 곳이 동시에 명령한다. 관제의 정지 · 양보도 안 통한다.
3. 명령에 vx 0.05 · 0.20, vy 0.38, wz 0.85 가 있다 → nvidia 정책은 0.15~0.25 m/s 에서 넘어진다.
4. 지도 범위가 x -20~12, y -8~12 로 고정 (실행 인자 없음). 병원은 x -46.6~30.4, y -4.2~39.8. 본 시험 복도 (x 19 까지) 도 벗어난다.
5. launch 파일은 시작할 때 같은 이름의 프로세스를 찾아 종료한다 (pkill). 통합 PC 에서 그대로 쓰지 말 것.

### 제안 구조
```
/robot1/scan, /robot1/odom, /map(고정 지도)
      → [새 노드] frontier_goal : 본 곳 지도 → 경계 → 다음 목표
           /robot1/explore/next_goal (PoseStamped, map)   /robot1/explore/status (String: EXPLORING/DONE, 남은 수)
           /robot1/explore/map (OccupancyGrid, 보기용)
      → mission_fsm (EXPLORE) → /robot_task → /robot1/navigate → path_planner → path_follower → /robot1/cmd_vel
      ← 성공/실패 : /robot1/explore/goal_result (String) → 실패한 곳 제외
```
- 목표를 정하는 곳만 바뀐다. 후보 확인 때 정지, 보급로봇과 양보, 제한 시간, 복귀는 지금 관제 그대로 쓴다.
- 가져올 코드: `_find_frontiers`, 제외 목록, `dilate_mask` (camera_map_explorer.py), 목표를 로봇 쪽으로 당기는 부분 (nav2_frontier_explorer.py).
- 고정 지도를 아는 상태에서 "아직 라이다로 안 본 곳" 을 찾는 방식이다. 지도를 모르는 탐색은 path_planner 의 map_topic 을 탐색 지도로 바꾸는 다음 단계.

### 관제에서 바꿀 곳 (세웅님 담당, 우리는 수정 안 함)
- mission_logic.py: `_nav_explore` 는 시작 때 받은 waypoints 를 번호로 꺼낸다. `on_robot1_result` 는 목록이 끝나면 탐색 종료.
  → explore_source (waypoints/frontier) 설정, 목표를 받을 때마다 목록에 추가, DONE 이면 종료.
- 목표를 기다리는 동안의 상태와 시간 초과 처리, 결과 JSON 의 waypoints_total 뜻도 정해야 한다.
- 원본을 안 바꾸고 먼저 시험: ~/ares_int_run 에 MissionFsm 을 상속한 시험용 노드를 두고 결과 처리 전에 다음 목표를 목록에 추가.

### 이름 · 좌표 · 시계
| 항목 | 지금 | 바꿀 값 |
|---|---|---|
| 토픽 | /map, /cmd_vel, /go2/camera/* | /robot1/explore/*, /robot1/scan, /robot1/odom |
| 프레임 | world, base, chassis_link | map. 로봇 위치는 TF 대신 /robot1/odom |
| 시계 | launch 가 use_sim_time true | false. 브리지 stamp 는 시뮬레이션 시각이므로 나이 비교는 받은 시각으로 |
| 지도 범위 | 고정값 | /map 의 크기와 원점을 그대로 사용 |
| 목표 여유 | 0.35 m | 걷기 설정에 맞춰 1.0~2.0 m 로 조절 |

TF 를 쓰지 않는 이유: 관제 launch 는 robot1 에 map→`odom` 을 내는데 브리지는 `robot1/odom`→`robot1/base_link` 라 이어지지 않는다 (robot2 는 이어진다).

### 우리 브리지가 주는 입력
| 필요한 것 | 있나 | 내용 |
|---|---|---|
| odom | 있음 | /robotN/odom 50 Hz, 병원 좌표 = map 좌표 |
| 라이다 | 있음 | /robotN/scan 10 Hz, 360도, 1도 간격, 0.1~12 m, 높이 0.30 m, 몸이 기울어도 수평 |
| TF | 일부 | robotN/odom → base_link → lidar_link. robot1 은 map 과 끊김 |
| 깊이 카메라 · camera_info | **없음** | 새로 달아야 하고 렌더 부하가 는다 |
| 시계 | 주의 | /clock 과 stamp 는 시뮬레이션 시각 |

라이다 높이 0.30 m 아래의 낮은 잔해는 못 본다 (--clear-debris bare 에서는 문제 없음). 먼 거리는 1도 간격이 벌어지므로 6~8 m 까지만 쓰고 격자는 0.1 m 권장.

## 5. 작업량 (추정)
| 때 | 일 | 시간 |
|---|---|---|
| 오늘 저녁 | frontier_goal 노드 + 단위 시험 | 2~3 시간 |
| 오늘 저녁 | 관제 상속 시험용 노드, fake_go2 + fake_lidar 로 Isaac 없이 한 바퀴 | 1.5~2 시간 |
| 오늘 저녁 (되면) | Isaac 1회, 넓은 복도만 | 1 시간 |
| 내일 | 세웅님과 정식 반영 (explore_source), 웹 표시 | 2~3 시간 |
| 내일 | 로봇 2대 · 후보 · 제한 시간까지 통합 시험 | 2~3 시간 |
| 나중 | 깊이 카메라, 지도를 모르는 탐색 | 1~2 일 |

## 위험
1. 걷기: 멈춘 뒤 · 느린 우회전에서 41~62도 쏠림이 있었다. 탐색은 멈춤과 방향 전환이 더 많다. **가장 큰 위험**
2. 시간: 0.5 m/s 로 180 초면 쉬지 않고 걸어도 90 m. 병원 전체는 한 임무에 못 돈다. 구역을 나누거나 제한 시간을 늘려야 한다.
3. 경계가 벽 쪽에 생겨 "막힌 칸" 목표가 나올 수 있다 → 고정 지도에서 여유를 확인하고 낸다.
4. 관제 담당 코드 변경이 필요하다 (인터페이스 합의 먼저).
5. test1 의 탐색 파일이 커밋 전이라 바뀔 수 있다. 쓸 부분은 출처를 적고 복사한다.

참고: run_go2_hospital_mapping.py 는 명령이 0 이면 정책을 멈추고 기본 자세로 서 있게 한다. 우리 문제 (멈춘 뒤 쏠림) 의 대처 후보지만, 정책이 다르므로 따로 시험해야 한다.
