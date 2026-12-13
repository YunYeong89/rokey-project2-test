# int4 SLAM 실험 기록

| 번호 | 제목 | 한 줄 결과 |
|---|---|---|
| [E01](E01_shadow1/README.md) | shadow1 전체 주행 | 임무 정상, SLAM 위치 오차 평균 4.023 m |
| [E02](E02_match_off/README.md) | 스캔 맞추기 끄기 | 오차 0 → TF · 입력 정상 |
| [E03](E03_params/README.md) | 설정값 비교 | 설정만으로는 2.5 m 아래로 안 내려감 |
| [E04](E04_missed_beams/README.md) | 안 맞은 빔 값 | 한 번 맞출 때 오차 0.26 → 0.02 m |
| [E05](E05_flat_corridor/README.md) | 평평한 복도 | 벽을 따라 밀어도 점수가 같음 |
| [E06](E06_lidar_slices/README.md) | 라이다 조각 빠짐 | 스캔의 92% 에서 조각이 빔. 나눠 쏘기는 시뮬레이터만 켰을 때만 효과 (33 → 3%) |
| [E07](E07_slam_lidar/README.md) | SLAM 전용 라이다 | 위치 오차 평균 4.0 → 0.03~0.06 m (3회). RTF 는 0.66 |
| [E08](E08_rtabmap/README.md) | slam_toolbox 와 RTAB-Map 비교 | 위치는 둘 다 통과 (0.066 / 0.015 m). 낮은 잔해는 둘 다 거의 못 봄. slam_toolbox 추천 |
| [E09](E09_rtf_again/README.md) | RTF 다시 재기 | 지난밤 코드도 오늘은 0.72 (지난밤 0.82) → 코드 탓이 아님 |
| [E10](E10_lidar1_ray/README.md) | robot1 라이다 교체 | 중단. 빈 조각 0~1%, 짧은 시험 RTF 0.90 → 1.00. 전체 주행은 다시 해야 함 |
| [E11](E11_rtf_after_reboot/README.md) | 재부팅 뒤 RTF | 전체 주행 0.70 → 0.82 (SLAM 켬 0.80). 세 조건 모두 기준 0.75 통과 |
| [E12](E12_bounds_and_phantom/README.md) | 범위 이탈 · 긴 탐색 | 길에 경계가 없던 것과 가짜 벽을 고침. 임무 178초, 범위 이탈 없음 |
| [E13](E13_lidar1_full/README.md) | robot1 광선 라이다 | RTF 0.80 → 0.87, 두 배치 모두 더 빠름 → 기본값. 사람에게 충돌 모양이 없던 것을 고침 |
| [E14](E14_slam_on/README.md) | --slam on 전체 임무 | 3번 모두 3/3 완료, 위치 오차 최대 0.07 m. RTF 는 그림자 모드와 같음 |
| [E15](E15_missed_person/README.md) | 놓친 사람 | 휠체어에 가려 잠깐만 보임. 두 방향에서 다시 보러 가게 고침 (일부러 일으킨 시험으로 확인) |
| [E16](E16_people_yolo/README.md) | 누운 사람 · 미세조정 YOLO | 보이는 누운 사람을 기본 24/214, 미세조정 193/214. 미세조정 추천 |
| [E17](E17_random_places/README.md) | 무작위 자리 | 6번, 18명 모두 찾음. 잘못 찾음 5건 (2건은 깊이를 앞 가구에서 읽음) |
| [E18](E18_repro/README.md) | 새로 받아 실행 | 빈 폴더에서 빌드 · 전체 실행 됨. YOLO 파이썬에 pyyaml 빠진 것을 고침 |
| [E19](E19_two_sessions/README.md) | PC 두 대처럼 나누기 | 3/3 완료. 카메라 쓰는 노드를 시뮬 PC 에 모으면 1.7 MB/s |
| E20 | Nav2 로 탐색 (비교) | 채택하지 않음: DWA 160 · 227초, Nav2 404 · 289초 (속도 한도가 1.0 과 0.6 m/s 로 달라 같은 조건은 아님). 기록은 `feature/int4-nav2explore` 브랜치 |
| [E21](E21_state_topics/README.md) | odom 오차 시험 준비 | 관절 · IMU 200 Hz, 정답 위치를 내는 옵션 (기본 끔), 녹화 1번. 추정기는 안 만듦 |
| [E22](E22_head_cam/README.md) | 돌아가는 머리 카메라 | RTF 가 0.16 떨어져 속도 시험에서 멈춤 (기준 0.05) |
| [E23](E23_launch/README.md) | launch 파일 | 한 묶음 223초, 두 묶음 235초 모두 3/3. run.py 와 같은 명령, Ctrl+C 한 번에 다 꺼짐 |
| [E24](E24_escape/README.md) | 몸 빼기가 범위를 지키게 | 실제 막힌 자리 26곳 계산에서 밖으로 18 → 0. 밖에서 시작하면 4초 만에 돌아옴 |
| [E25](E25_side/README.md) | 옆 사람 지나침: 고정 · 몸 돌리기 · 120도 · 머리 카메라 | 옛 주행에서 옆 5/16 지나침. 추천 `--side fov120` (RTF 손해 없음). 머리 카메라는 RTF 0.74 로 탈락 |
| [E26](E26_wall/README.md) | 한쪽 벽만 따라가는 탐색 | 배치 A 262 → 207초, B 257 → 312초. 합치면 같음. 기본으로 권하지 않음 |
| [E27](E27_seeds/README.md) | 무작위 배치 20번 (`--seed`) | 씨앗 1~10: 완료 9/10, 사람 29/30. 새 씨앗 11~20: 10/10, 30/30. 실패 1번은 보급로봇 갇힘 |
| [E28](E28_yolo/README.md) | YOLO 정량 평가 (처음 보는 자리 300장) | mAP50 기본 0.22 → 미세조정 0.72. 누운 사람 재현율 0.05 → 0.64 / 0.48 |
| [E29](E29_position/README.md) | 사람 좌표 정확도 | 평균 0.18 m. 0.5 m 넘는 9번 중 7번은 앞 물체의 거리를 읽은 것 |
| [지도 비교](E00_map_compare/README.md) | 매퍼와 SLAM 지도 | SLAM 벽의 99.9% 가 매퍼 벽과 일치 |

센서 기록과 로그는 `~/ares_logs/int4slam/` 에 있고, 커밋하거나 올리지 않는다.

그림과 영상: https://github.com/YunYeong89/rokey-project2-test/releases/tag/int4-slam-20261213

E11 부터 (12/13 밤샘): https://github.com/YunYeong89/rokey-project2-test/releases/tag/int4-night2-20261213
