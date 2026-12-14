# E08 slam_toolbox 와 팀원 RTAB-Map 비교 (같은 기록)
- 관찰: 팀에는 카메라로 지도를 만드는 RTAB-Map 설정 (test1 launch_go2_rtabmap_2d.sh) 도 있다. 카메라를 쓰니 낮은 잔해가 보일 수 있다.
- 원인 추정: 비교할 것은 위치 오차, 계산량, 지도에 무엇이 남는가.
- 실험: shadow3 기록 (라이다 + 카메라) 을 실제 속도로 한 번씩 재생 (`bin/e08.sh slam`, `bin/e08.sh rtab`). RTAB-Map 설정값은 원본에서 그대로 읽고 (Reg/Strategy 0, Grid/Sensor 1, Grid/RangeMax 5.5 등), 프레임과 토픽 이름만 `robot1/...` 로 바꿨다.
- 결과:

| 항목 | slam_toolbox | RTAB-Map |
|---|---|---|
| 위치 오차 평균 / 최대 [m] | 0.066 / 0.123 | **0.015 / 0.047** |
| 방향 오차 평균 / 최대 [도] | 0.29 / 0.61 | 0.23 / 0.92 |
| 처리 시간 | 결과 지연 최대 0.02 s (계산 시간은 따로 안 나옴) | 한 장 평균 0.0209 / 최대 0.064 s, 지연 중앙 0.12 s |
| CPU 평균 / 최대 (코어 하나 = 100%) | **1.9 / 9.0%** | 7.2 / 24.9% |
| 매퍼가 찍은 낮은 잔해 (12~24 cm) 중 10 cm 안에 벽이 있는 비율 | 8% | 8% |

[그림: 오차](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E08_error_compare.png)
[그림: 지도](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E08_maps.png)
[그림: 잔해](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-slam-20261213/E08_debris_zoom.png)

- 낮은 잔해: 두 쪽 다 거의 안 보인다. RTAB-Map 은 매퍼가 낮은 잔해로 찍은 칸의 66% 를 빈칸으로 봤다. 대신 책상 다리나 가구 안쪽처럼 라이다 높이보다 낮거나 높은 물체는 더 자세하다. 매퍼 지도도 정답은 아니라 (번진 점이 있다) 비율은 참고용이다.
- 범위: RTAB-Map 은 카메라가 본 쪽만 (앞쪽, 5.5 m) 채워 방의 남서쪽과 벽 일부가 빈다. slam_toolbox 는 한 바퀴를 보므로 벽이 이어진다.
- 결론: **slam_toolbox 추천. 한 바퀴를 다 봐서 벽이 끊기지 않고 CPU 도 적게 들며, 낮은 잔해는 어느 쪽을 써도 매퍼의 깊이 층이 따로 필요하다.**
- 주의: 둘 다 오차 없는 odom 을 받는다. RTAB-Map 의 오차가 더 작은 것은 odom 을 거의 그대로 쓴 덕일 수 있어, odom 에 오차를 섞은 비교가 있어야 어느 쪽이 정확한지 말할 수 있다.
