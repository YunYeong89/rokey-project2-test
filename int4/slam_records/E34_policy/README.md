# E34 걷는 정책 비교: mixed_74k ↔ 팀원 flat_sprint · rough_fast

**결론: 지금 정책 (mixed_74k) 을 그대로 쓴다.** 기본값은 바꾸지 않았다.
- flat_sprint 는 팀원 원래 코드에서도 몸 높이 0.15 m 로 기어가고 제자리 회전을 못 한다. 잔해도 0/5 로 못 지난다.
- rough_fast 는 똑바로 걷기는 비슷하지만 옆걸음 · 출발 정지에서 크게 흔들리고, 임무 3번에서 모두 넘어졌다 (합 9번, mixed_74k 는 0번).

## 정책 차이
| 항목 | mixed_74k | flat_sprint | rough_fast |
|---|---|---|---|
| 관측 | 45 × 10번치. 각속도, 중력 방향, 명령, 관절 위치 · 속도, 지난 행동 | 48. 맨 앞에 몸 선속도가 더 있음 | 48 + 발밑 높이 187 |
| 크기 조정 | 각속도 0.25, 명령 (0.5, 1, 1), 관절 속도 0.05 | 없음 | 없음 (높이는 -1 ~ 1 로 자름) |
| 관절 순서 | 다리별 | 관절 종류별 | 관절 종류별 |
| 힘 | PD 25 / 0.5, 고정 제한 | PD 25 / 0.5 + 모터 곡선 | 같음 |
| 같은 것 | 행동 크기 0.25, 기본 자세, 50 Hz 제어 / 200 Hz 물리 | | |

팀원 정책 둘은 몸 선속도를, rough_fast 는 발밑 높이까지 쓴다. 시뮬은 정답 값을 넣지만 실제 로봇은 따로 추정해야 한다.
`poc_02_report.json` 의 평지 성적은 rough_fast 것으로 보인다: 확인 코드의 평지 정책 기본값이 rough_fast 이고, 다시 재니 0.773 m/s 로 똑같다.

## 연결 확인 (팀원 코드 → 우리 시뮬, 같은 명령)
| | 전진 0.5 | 회전 0.8 | 몸 높이 |
|---|---|---|---|
| flat_sprint | 0.41 → 0.49 | 0.02 → 0.00 | 0.15 → 0.13 m |
| rough_fast | 0.48 → 0.51 | 0.74 → 0.64 | 0.40 → 0.39 m |

연결부 `int4/walk_policy.py`, 고르기 `sim_2robots.py --policy`. 정책 파일은 저장소에 없다 (`~/ares_policies`, 꺼내는 법은 walk_policy.py 위쪽).

## 걸음 시험 (`int4/tools/gait_test.py`, 정책마다 1번)
| 실제 값 | mixed_74k | flat_sprint | rough_fast |
|---|---|---|---|
| 전진 0.2 / 0.5 / 1.0 m/s | 0.19 / 0.48 / 1.00 | 0.17 / 0.49 / 1.02 | 0.24 / 0.51 / 0.99 |
| 제자리 회전 0.5 / 1.0 rad/s | 0.48 / 0.99 | 0.02 / 0.00 | 0.45 / 0.87 |
| 옆걸음 +0.25 / -0.25 m/s | +0.23 / -0.21 | +0.28 / -0.16 | +0.21 / -0.27 |
| 옆걸음 때 최대 roll / pitch | 2.7 / 4.3° | 4.5 / 2.5° | 21 / 19° |
| 출발 5번 중 최대 기울기 | 6.9° | 4.2° | 28.5° |
| 잔해 6.5 m 통과 | 5/5 | 0/5 | 4/5 |
| 발 미끄러짐 / 떨림 (전진 0.5) | 0.07 m/m / 0.046 rad | 1.15 / 0.089 | 0.08 / 0.050 |
| 정책 시간 (관측 포함) | 0.8 ms | 0.3 ms | 1.3 ms |

넘어짐은 모두 0. 구간별 숫자는 `data/`. 바닥 마찰을 0.8 로 올려도 rough_fast 의 흔들림은 남았다 (`data/flat_rough_fast_grip0.8.json`).

## 임무 시험 (`--stack full`, 배치 3가지 × 1번)
| 배치 | 정책 | 시간 | 찾음 / 잘못 | 넘어짐 | 끼임 | 로봇 최소 거리 | 못 본 곳 | RTF 평균 (최저) |
|---|---|---|---|---|---|---|---|---|
| 1 | mixed_74k | 271 s | 2/3, 1 | 0 | 0 | 2.06 m | 0.6 m² | 0.83 (0.71) |
| 1 | rough_fast | 166 s | 3/3, 0 | **7** | 0 | 0.75 m | **105.6 m²** | 0.77 (0.68) |
| 2 | mixed_74k | 744 s | 3/3, 4 | 0 | 0 | 0.90 m | 3.1 m² | 0.82 (0.71) |
| 2 | rough_fast | 128 s | **0/3**, 0 | 1 | 0 | 3.79 m | **110.3 m²** | 0.78 (0.68) |
| 3 | mixed_74k | 223 s | 3/3, 0 | 0 | 0 | 0.90 m | 2.6 m² | 0.83 (0.72) |
| 3 | rough_fast | 713 s | 3/3, 2 | 1 | 1 | **0.35 m** | 0.8 m² | 0.77 (0.66) |

- rough_fast 의 배치 1 · 2 시간이 짧은 것은 빨라서가 아니다. 넘어진 뒤 갈 수 있는 길이 없다고 판단해 탐색을 일찍 끝냈다. 넘어질 때 기운 센서가 지도에 가짜 벽을 남긴 것으로 **추정**한다 (확인하지 않음).
- 넘어진 순간: 배치 1 은 멈춤 명령으로 서 있을 때, 배치 2 · 3 은 앞 · 옆 · 회전 명령이 함께 있을 때. 걸음 시험에서 흔들린 동작과 같다.

## 영상 (시뮬 화면, 1배속. 임무는 시뮬 시간 4배속)
[정답: flat_sprint ¦ rough_fast](https://github.com/YunYeong89/rokey-project2-test/releases/download/policy-20261214/01_team_code_flat_vs_rough.mp4) · [팀원 코드 ¦ 우리 시뮬, flat_sprint](https://github.com/YunYeong89/rokey-project2-test/releases/download/policy-20261214/02_team_vs_ours_flat_sprint.mp4) · [같은 비교, rough_fast](https://github.com/YunYeong89/rokey-project2-test/releases/download/policy-20261214/03_team_vs_ours_rough_fast.mp4) · [걸음 mixed_74k ¦ rough_fast](https://github.com/YunYeong89/rokey-project2-test/releases/download/policy-20261214/04_gait_mixed74k_vs_rough_fast.mp4) · [걸음 mixed_74k ¦ flat_sprint](https://github.com/YunYeong89/rokey-project2-test/releases/download/policy-20261214/05_gait_mixed74k_vs_flat_sprint.mp4) · [임무 1 mixed_74k](https://github.com/YunYeong89/rokey-project2-test/releases/download/policy-20261214/06_mission_seed1_mixed74k_4x.mp4) · [임무 1 rough_fast](https://github.com/YunYeong89/rokey-project2-test/releases/download/policy-20261214/07_mission_seed1_rough_fast_4x.mp4)

## 한계
- 걸음 시험 1번씩, 임무는 배치마다 1번씩이라 작은 차이는 믿을 수 없다. 넘어짐 (0 ↔ 9) 은 배치 3가지 모두 같은 방향이다.
- 속도 조절기와 DWA 는 mixed_74k 에 맞춰져 있다. rough_fast 에 맞게 옆걸음 · 급정지를 줄이면 나아질 수 있지만 시험하지 않았다.
- 병원 바닥 마찰 (0.5) 은 팀원 학습 · 시험 (0.85 안팎) 보다 미끄럽다.
- mixed_74k 는 멈춤 명령이면 정책을 끄고 자세를 고정하지만 (원래 방식), 팀원 정책은 계속 정책이 서 있는다.
