# E01 shadow1: 임무는 정상, SLAM 위치는 크게 틀림
- 관찰: 사람 3명을 모두 찾고 지원까지 끝냈다 (356초, 넘어짐 0). 그런데 옆에서 돌린 SLAM 의 위치는 평균 4.023 m, 최대 11.453 m 틀렸고 지도에 벽이 거의 없었다.
- 원인 추정: 센서 값, 위치 정보(TF), SLAM 설정 중 하나.
- 실험: `run.py --stack full --slam shadow` 전체 시나리오 1회. 센서를 기록해 두고 나중에 다시 재생할 수 있게 했다.
- 결과:

| 항목 | 값 | 기준 |
|---|---|---|
| 위치 오차 평균 / 최대 | 4.023 / 11.453 m | 평균 0.15 m 이하 |
| 방향 오차 평균 / 최대 | 25.1 / 48.64 도 | - |
| RTF (걷는 동안) | 약 0.70 | 0.75 이상 |

[그림: 경로](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E01_path_overlay.png)
[그림: 오차](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E01_error_time.png)
- 결론: 기존 시스템에는 영향이 없다. SLAM 은 첫 걸음부터 뒤로 끌린다 → E02 에서 입력부터 확인.
