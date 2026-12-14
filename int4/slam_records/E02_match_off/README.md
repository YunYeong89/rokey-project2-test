# E02 스캔 맞추기를 끄면 오차 0
- 관찰: E01 에서 첫 걸음부터 위치가 뒤로 끌렸다.
- 원인 추정: TF 나 입력 경로가 틀렸다면, 스캔 맞추기를 꺼도 위치가 틀려야 한다.
- 실험: 같은 기록을 `use_scan_matching=false` 로 재생. 시험 재생 명령: `bin/replay.sh <이름> shadow1/bag 4 <도메인> 키=값` (시뮬레이터 없이 기록만 4배속 재생)
- 결과: 위치 오차 평균 4.02 → 0.0 m, 방향 오차 25.1 → 0.0 도.

[그림: 오차](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E02_error_time.png)
- 결론: TF 와 입력 경로는 정상. 문제는 스캔 맞추기 안에 있다. 이 실험의 오차 0 은 SLAM 이 잘한 것이 아니라, 시뮬레이터의 정확한 odom 을 그대로 쓴 값이다.
