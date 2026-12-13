# 지도 비교: 매퍼 지도와 SLAM 지도 (shadow1, 스캔 맞추기 끔)
- 관찰: 두 지도의 벽이 얼마나 같은가.
- 원인 추정: 매퍼는 깊이 카메라로 낮은 잔해까지 찍고, SLAM 은 라이다 높이의 벽만 찍는다. 다르게 보여야 정상이다.
- 실험: 같은 기록. SLAM 은 E02 (스캔 맞추기 끔) 의 지도라 위치 오차가 0 이다. 즉 지도 그리는 방식만 비교한다.
- 결과:

| 항목 | 값 |
|---|---|
| 벽 셀 IoU (같은 칸만) | 0.13 |
| SLAM 벽 중 매퍼 벽에서 10 cm 안 | 99.9% |
| 매퍼 벽 중 SLAM 벽에서 10 cm 안 | 32% |

[그림: 지도](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E00_maps.png)
[그림: 차이](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E00_diff.png)
- 결론: SLAM 벽은 거의 다 맞다. IoU 가 낮은 것은 매퍼에만 있는 잔해와 두꺼운 벽 때문이다. SLAM 지도만으로 길을 찾으면 낮은 잔해를 못 보므로 깊이 장애물을 합쳐야 한다.
