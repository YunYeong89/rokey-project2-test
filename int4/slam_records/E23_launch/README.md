# E23 launch 파일로 실행 (ares_bringup)
- 왜: 시연과 제출은 `ros2 launch` 한 줄로, 실험은 지금처럼 `run.py` 로.
- 방법: 노드 명령을 `int4/stack_cmds.py` 로 빼고 `run.py` 와 launch 가 함께 읽는다. launch 파일은 `src/ares_bringup/launch/` 의 robot_sim, control_center, full_mission.

## run.py 가 그대로인지
- 빼내기 전과 뒤의 `run.py` 가 만드는 명령을 인자 조합 216가지 (stack, slam, yolo, 시뮬 인자, only) 로 비교: **모두 글자까지 같다.**
- 짧은 실행 1번 (`--stack full --slam on`, 45초): 노드 10개가 모두 켜지고, 끈 뒤 남은 프로세스 0.

## 전체 임무 (배치 A, `--slam on`, 광선 라이다, 기본 YOLO)
| | 찾은 사람 | 잘못 찾음 | 지원 | 시간 | 넘어짐 / 끼임 | RTF (최저) |
|---|---|---|---|---|---|---|
| E14 run.py, 한 묶음 | 3/3 | 0 | 3/3 | 219초 | 0 / 0 | 0.87 (0.83) |
| **full_mission.launch.py** | 3/3 | 0 | 3/3 | 223초 | 0 / 0 | 0.87 (0.83) |
| E19 run.py --only, 두 묶음 (녹화) | 3/3 | 0 | 3/3 | 284초 | 0 / 0 | 0.85 (0.81) |
| **robot_sim + control_center** (녹화) | 3/3 | 0 | 3/3 | 235초 | 0 / 0 | 0.85 (0.79) |

RTF 는 네 주행 모두 `sim.log` 의 5초 평균으로 같은 방법으로 구했다 (탐색 시작 뒤). 시간은 주행마다 수십 초씩 달라 (E20) launch 가 더 빠르거나 느리다고 볼 수 없다. 두 묶음 시험도 한 PC 안이다.

## 끄기와 다시 켜기
| 시험 | 결과 |
|---|---|
| full_mission 에서 Ctrl+C 한 번 | 프로세스 39개가 6초에 모두 꺼짐. 남은 것 0, GPU 빈 상태 |
| robot_sim / control_center 에서 각각 Ctrl+C 한 번 | 1.2초 / 1.6초에 모두 꺼짐. 남은 것 0 |
| 노드 하나 (filter) 강제 종료 | 2초 뒤 다시 켜짐 |
| 시뮬레이터 강제 종료 | 다시 켜져 준비까지 감. 로봇과 시각이 처음으로 돌아가므로 **하던 임무를 이어 가는지는 시험하지 않았다** |
| `ROS_LOCALHOST_ONLY=1` 로 실행 | 경고가 나옴. 값은 그대로 둠 |
| tmux 창을 그냥 닫음 | 22초 뒤 확인했을 때 남은 프로세스 0 |

## 알아둘 것
- 두 묶음 주행의 SLAM 위치 오차 최대가 0.168 m 였다 (평균 0.024). 한 묶음은 최대 0.092 m. 앞서 정한 기준 0.15 m 를 잠깐 넘었고 임무에는 영향이 없었다. 원인은 보지 않았다.
- launch 는 자기가 띄운 프로세스 하나에만 신호를 보낸다. Isaac (`python.sh` 안의 파이썬) 과 nav (launch 안의 launch) 의 속이 남지 않게 `int4/group.py` 가 묶음째 끈다.
- 기본값: `slam` 은 요청대로 `on` (run.py 는 `off`). `people` 과 `lidar2:=ray` 는 RUN_INT4.md 의 run.py 예시와 같은 값이다 (run.py 에 아무것도 안 주면 test1 자리 3명, rtx).
- `yolo:=finetuned` 와 `headless:=false` 는 launch 로 전체 주행을 해 보지 않았다 (명령이 run.py 와 같은 것까지만 확인).

[영상: robot_sim + control_center 전체 주행 (Isaac + 웹, 4배속)](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/S12_launch_two_sessions.mp4)
