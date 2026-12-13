# E07 SLAM 전용 라이다: 위치 오차 4.0 → 0.03 m
- 관찰: 안 맞은 빔을 고쳐도 (E04) 재생 오차가 0.9 m 남았다. 복도는 평평하고 (E05) 라이다 조각이 빠진다 (E06).
- 원인 추정: 잘린 벽의 끝이 로봇과 같이 움직여 "안 움직였다" 로 보인다. 빠지지 않는 스캔을 주면 낫는다.
- 실험: 물리 엔진 광선으로 720줄 라이다를 만들어 (몸 위 0.47 m, 10 Hz, 5프레임에 나눠 쏨) SLAM 에만 준다. 안 맞은 빔은 NaN. odom 을 더 믿는 설정 (distance_variance_penalty 0.1 등). 탐색과 매퍼는 원래 라이다를 그대로 쓴다.
  - 실행: `run.py --stack full --slam shadow` (shadow2, on1, shadow3), `--slam off` (off1). 모두 같은 사람 배치
- 결과:

| 실행 | 위치 평균 / 최대 [m] | 방향 평균 / 최대 [도] | RTF 평균 / 최저 |
|---|---|---|---|
| shadow1 | 4.023 / 11.453 | 25.1 / 48.64 | 0.72 / 0.67 |
| shadow2 | 0.027 / 0.088 | 0.06 / 0.6 | 0.66 / 0.62 |
| on1 | 0.04 / 0.125 | 0.11 / 0.72 | 0.67 / 0.63 |
| shadow3 | 0.061 / 0.114 | 0.12 / 0.37 | 0.66 / 0.6 |
| off1 (SLAM 끔) | - | - | 0.71 / 0.66 |

| 실행 | 임무 | 찾은 사람 | 지원 | 걸린 시간 [s] |
|---|---|---|---|---|
| shadow2 | 완료 | 3/3 | 3/3 | 327 |
| on1 | 완료 | 3/3 | 3/3 | 295 |
| shadow3 (카메라 · 화면 녹화) | 완료 | **2/3** | 2/2 | 338 |
| off1 (SLAM 끔) | **시간 초과** | 3/3 | 3/3 | 720 |

[그림: 전후](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E07_before_after.png)
[그림: 경로](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E07_path_overlay.png)
[그림: 오차](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E07_error_time.png)
[그림: 지도](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E07_maps.png)
[그림: 차이](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E07_diff.png)

영상 (4배속, 왼쪽 Isaac, 오른쪽 자라는 SLAM 지도): [shadow3_isaac_slam_x4.mp4](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E07_shadow3_isaac_slam_x4.mp4)
- 결론: 원인 맞음. 스캔과 설정을 함께 바꿨으므로 둘의 몫은 나누지 않았다. 가짜 벽은 보이지 않는다 (SLAM 에만 있는 셀은 매퍼가 못 본 복도 벽).
  - odom 은 시뮬레이터의 오차 없는 값이고 그것을 많이 믿는 설정이다. 실제 로봇에서 이만큼 정확하다는 뜻이 아니다.
  - 임무 결과의 차이 (2/3, 시간 초과) 는 SLAM 탓이 아니다. 그림자 모드는 탐색에 아무것도 주지 않고, 시간 초과는 SLAM 을 끈 실행이다. 탐색 자체가 실행마다 달라진다.
  - SLAM 을 켜면 RTF 가 약 0.04~0.05 낮아진다. 하지만 꺼도 0.71 이라 기준 0.75 를 못 넘는다.
