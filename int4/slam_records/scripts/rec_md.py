from rec_lib import *
J=json.load(open(L+"retro.json")); pre,post=open(L+"tab_pre.md").read(),open(L+"tab_post.md").read(); s=J["s1"]; T="시험 재생 명령: `bin/replay.sh <이름> shadow1/bag 4 <도메인> 키=값` (시뮬레이터 없이 기록만 4배속 재생)"
mk("E01_shadow1",f"""# E01 shadow1: 임무는 정상, SLAM 위치는 크게 틀림
- 관찰: 사람 3명을 모두 찾고 지원까지 끝냈다 (356초, 넘어짐 0). 그런데 옆에서 돌린 SLAM 의 위치는 평균 {s['pos_mean_m']} m, 최대 {s['pos_max_m']} m 틀렸고 지도에 벽이 거의 없었다.
- 원인 추정: 센서 값, 위치 정보(TF), SLAM 설정 중 하나.
- 실험: `run.py --stack full --slam shadow` 전체 시나리오 1회. 센서를 기록해 두고 나중에 다시 재생할 수 있게 했다.
- 결과:

| 항목 | 값 | 기준 |
|---|---|---|
| 위치 오차 평균 / 최대 | {s['pos_mean_m']} / {s['pos_max_m']} m | 평균 0.15 m 이하 |
| 방향 오차 평균 / 최대 | {s['yaw_mean_deg']} / {s['yaw_max_deg']} 도 | - |
| RTF (걷는 동안) | 약 0.70 | 0.75 이상 |

![경로](path_overlay.png)
![오차](error_time.png)
- 결론: 기존 시스템에는 영향이 없다. SLAM 은 첫 걸음부터 뒤로 끌린다 → E02 에서 입력부터 확인.""",{"run":"shadow1",**s,"rtf_moving_approx":.70,"found":3,"false":0,"support_ok":3,"falls":0,"sim_seconds":356,"scan_any_slice_empty":J["e6"]["any"]})
n=J["nomatch"]
mk("E02_match_off",f"""# E02 스캔 맞추기를 끄면 오차 0
- 관찰: E01 에서 첫 걸음부터 위치가 뒤로 끌렸다.
- 원인 추정: TF 나 입력 경로가 틀렸다면, 스캔 맞추기를 꺼도 위치가 틀려야 한다.
- 실험: 같은 기록을 `use_scan_matching=false` 로 재생. {T}
- 결과: 위치 오차 평균 4.02 → {n['pos_mean_m']} m, 방향 오차 25.1 → {n['yaw_mean_deg']} 도.

![오차](error_time.png)
- 결론: TF 와 입력 경로는 정상. 문제는 스캔 맞추기 안에 있다. 이 실험의 오차 0 은 SLAM 이 잘한 것이 아니라, 시뮬레이터의 정확한 odom 을 그대로 쓴 값이다.""",n)
mk("E03_params",f"""# E03 설정값 비교: 설정만으로는 낫지 않음
- 관찰: 스캔 맞추기를 켜면 위치가 틀린다.
- 원인 추정: 우리 설정 파일에 빠진 값이 있거나, 기본값이 맞지 않는다.
- 실험: 공식 설정을 모두 넣은 것(`official`)과, 거기서 몇 값씩 바꾼 것을 같은 기록으로 재생. {T}
  - dv, av, min = odom 을 믿는 세기 / smear = 벽을 번지게 하는 폭 / link = 옛 스캔과 잇는 기준 / noloop = 루프 닫기 끔
  - `x_` 로 시작하는 것은 설정 대신 스캔 모양을 바꾼 것 (n4 = 빔을 1/4 로, infnan = 안 맞은 빔을 inf 로), `rawscan` 은 원본 라이다
- 결과:

{pre}

![비교](params_bar.png)
- 결론: 설정은 주된 원인이 아니다. 가장 나은 것도 2.5 m. 같은 설정을 다시 재생해도 값이 조금씩 달라진다 (E01 4.0 m, 재생 6.5 m) → 작은 차이에 의미를 두지 않는다. 다음은 스캔 값 자체 (E04).""",J["pre"])
e=J["e4"]
mk("E04_missed_beams",f"""# E04 "안 맞은 빔 = 12.5 m" 가 가짜 벽이 됨
- 관찰: SLAM 계산 부분만 따로 불러 보니 걸음마다 거의 똑같이 {e['before']:.2f} m 씩 뒤로 밀렸다. 찾는 범위(±0.25 m)의 끝이다. 합성한 방에서는 1 cm 안으로 맞았다.
- 원인 추정: 안 맞은 빔을 12.5 m 로 채운 것은 제 설계였다 (빈 공간을 칠하려고). 소스를 읽어 보니 스캔 맞추기는 최대 거리 밖의 점도 버리지 않고 쓴다. 그래서 반지름 12.5 m 원과 로봇 중심의 점(0 m)이 로봇과 함께 움직이고, SLAM 은 "안 움직였다" 고 판단한다.
- 실험: 안 맞은 빔과 지운 빔을 NaN 으로만 바꿔 다시 계산. inf 는 그 뒤의 점까지 버리게 만들어 쓸 수 없다.
- 결과:

| | 바꾸기 전 | 바꾼 뒤 |
|---|---|---|
| 한 번 맞출 때 오차 (중앙값) | {e['before']:.2f} m | {e['after']:.2f} m |
| 0.1 m 넘게 틀린 횟수 | 대부분 | {e['over']} / {e['n']} |

![스캔](scan_points.png)
![걸음 오차](step_error.png)

전체 주행을 재생한 결과 (n_ = NaN + odom 을 더 믿게):

{post}

![설정](nan_params_bar.png)
- 결론: 원인 맞음 (첫 번째 원인). 하지만 전체 오차는 아직 0.9 m. 남은 오차는 거의 북쪽 긴 복도에서 생긴다 → E05.""",{"step_error_median_m":{"before":e["before"],"after":e["after"]},"steps_over_0.1m_after":e["over"],"steps":e["n"],"replay":J["post"]})
a,b=J["e5"].values()
mk("E05_flat_corridor",f"""# E05 벽 하나만 보이는 복도에서는 앞뒤를 가릴 수 없음
- 관찰: E04 뒤에 남은 큰 오차가 북쪽 복도 (y ≈ 10 m) 왕복 구간에 몰려 있고, 모두 앞뒤 방향이다.
- 원인 추정: 매끈한 벽 하나만 보이면 벽을 따라 앞뒤로 밀어도 똑같이 맞는다.
- 실험: 정답 자리에서 스캔을 ±0.5 m 밀어 가며 앞선 스캔 10개와 맞는 정도를 계산.
- 결과 (최고 점수를 1 로):

| 장소 | 정답 자리 | 벽을 따라 26 cm 뒤로 | 벽에서 26 cm 떨어지게 |
|---|---|---|---|
| 벽이 여러 방향 (t=300 s) | {a['score_true']} | {a['score_x_minus_0_26']} | {a['score_y_minus_0_26']} |
| 북쪽 복도 (t=120 s) | {b['score_true']} | **{b['score_x_minus_0_26']}** | {b['score_y_minus_0_26']} |

![점수](score_map.png)
- 결론: 원인 맞음. 복도에서는 뒤로 밀린 자리가 정답보다 점수가 조금 높기까지 하다. odom 을 더 믿게 하면 줄어든다. 다만 이 구간은 라이다 앞쪽 조각도 비어 있었다 (E06). 두 원인이 겹쳐 있어, 몫은 새 라이다로 다시 달려 봐야 나뉜다.""",J["e5"])
v=J["e6"]["empty"]
mk("E06_lidar_slices",f"""# E06 라이다 한 바퀴에서 조각이 통째로 빠짐
- 관찰: 복도에서 바로 옆 벽은 보이는데 같은 벽의 앞쪽이 "안 맞음" 이었다. 비는 경계가 몸 기준으로 정확히 72도 간격이다.
- 원인 추정: 라이다는 1초에 10바퀴, 화면 갱신은 50번 → 한 바퀴가 5조각으로 나온다. 화면 갱신이 밀리면 그 조각이 버려진다.
- 실험: 시뮬레이터만 켜고 robot1 을 제자리에서 23초쯤 돌려 조각마다 빈 비율을 쟀다 (`bin/simonly.sh`, `bin/slice.py`).
- 결과: shadow1 에서는 스캔의 {J['e6']['any']*100:.0f}% 가 한 조각 이상 비었다.

| 조건 (시뮬레이터만) | 조각별 빈 비율 [%] 0~72 / 72~144 / 144~216 / 216~288 / 288~360도 | RTF |
|---|---|---|
| 지난밤 방식 (robot2 광선 360줄을 한 프레임에) | 0 / 33 / 1 / 1 / 7 | 0.95 |
| 화면 갱신을 기다리게 | 0 / 0 / 0 / 0 / 0 | **0.58** (너무 느림) |
| robot2 광선을 5프레임에 나눔 | 2 / 3 / 2 / 5 / 1 | 0.92 |
| 위와 같은 설정, 다시 | 2 / 4 / 1 / 5 / 2 | 0.94 |

![빈 비율](slice_empty.png)
![극좌표](polar_scan.png)
![전후](spread_before_after.png)
- **바로잡음**: 나눠 쏘기의 효과 (33 → 3%) 는 시뮬레이터만 켰을 때뿐이다. 전체 주행에서는 SLAM 을 꺼도 (off1) 72~144도 조각이 31% 비었다. 원래 라이다의 문제는 아직 남아 있다.
- 결론: 화면 갱신이 밀려 조각이 버려진다는 추정과 맞다. robot1 의 장애물 회피도 같은 라이다를 쓰므로 끼임과 관련이 있을 수 있다 (아직 확인 안 함). SLAM 에는 빠지지 않는 라이다를 따로 준다 → E07.""",{"shadow1_slice_empty":dict(zip(["0-72","72-144","144-216","216-288","288-360"],v)),"shadow1_any_empty":J["e6"]["any"],"spin_test_empty_pct":{"burst":[0,33,1,1,7],"wait_idle":[0]*5,"spread":[2,3,2,5,1],"spread_repeat":[2,4,1,5,2]},"spin_test_rtf":{"burst":.95,"wait_idle":.58,"spread":.92,"spread_repeat":.94}})
m=J["map"]
mk("E00_map_compare",f"""# 지도 비교: 매퍼 지도와 SLAM 지도 (shadow1, 스캔 맞추기 끔)
- 관찰: 두 지도의 벽이 얼마나 같은가.
- 원인 추정: 매퍼는 깊이 카메라로 낮은 잔해까지 찍고, SLAM 은 라이다 높이의 벽만 찍는다. 다르게 보여야 정상이다.
- 실험: 같은 기록. SLAM 은 E02 (스캔 맞추기 끔) 의 지도라 위치 오차가 0 이다. 즉 지도 그리는 방식만 비교한다.
- 결과:

| 항목 | 값 |
|---|---|
| 벽 셀 IoU (같은 칸만) | {m['wall_iou']} |
| SLAM 벽 중 매퍼 벽에서 10 cm 안 | {m['slam_wall_near_mapper_wall_10cm']*100:.1f}% |
| 매퍼 벽 중 SLAM 벽에서 10 cm 안 | {m['mapper_wall_near_slam_wall_10cm']*100:.0f}% |

![지도](maps.png)
![차이](diff.png)
- 결론: SLAM 벽은 거의 다 맞다. IoU 가 낮은 것은 매퍼에만 있는 잔해와 두꺼운 벽 때문이다. SLAM 지도만으로 길을 찾으면 낮은 잔해를 못 보므로 깊이 장애물을 합쳐야 한다.""",m)
x=json.load(open(M+"E07_slam_lidar/metrics.json")); row=lambda r:f"| {r} | {x[r]['pos_mean_m']} / {x[r]['pos_max_m']} | {x[r]['yaw_mean_deg']} / {x[r]['yaw_max_deg']} | {x[r]['rtf_mean']} / {x[r]['rtf_min']} |"
open(M+"E07_slam_lidar/README.md","w").write(f"""# E07 SLAM 전용 라이다: 위치 오차 4.0 → 0.03 m
- 관찰: 안 맞은 빔을 고쳐도 (E04) 재생 오차가 0.9 m 남았다. 복도는 평평하고 (E05) 라이다 조각이 빠진다 (E06).
- 원인 추정: 잘린 벽의 끝이 로봇과 같이 움직여 "안 움직였다" 로 보인다. 빠지지 않는 스캔을 주면 낫는다.
- 실험: 물리 엔진 광선으로 720줄 라이다를 만들어 (몸 위 0.47 m, 10 Hz, 5프레임에 나눠 쏨) SLAM 에만 준다. 안 맞은 빔은 NaN. odom 을 더 믿는 설정 (distance_variance_penalty 0.1 등). 탐색과 매퍼는 원래 라이다를 그대로 쓴다.
  - 실행: `run.py --stack full --slam shadow` (shadow2, on1, shadow3), `--slam off` (off1). 모두 같은 사람 배치
- 결과:

| 실행 | 위치 평균 / 최대 [m] | 방향 평균 / 최대 [도] | RTF 평균 / 최저 |
|---|---|---|---|
{row('shadow1')}
{row('shadow2')}
{row('on1')}
{row('shadow3')}
| off1 (SLAM 끔) | - | - | {x['off1']['rtf_mean']} / {x['off1']['rtf_min']} |

| 실행 | 임무 | 찾은 사람 | 지원 | 걸린 시간 [s] |
|---|---|---|---|---|
| shadow2 | 완료 | 3/3 | 3/3 | 327 |
| on1 | 완료 | 3/3 | 3/3 | 295 |
| shadow3 (카메라 · 화면 녹화) | 완료 | **2/3** | 2/2 | 338 |
| off1 (SLAM 끔) | **시간 초과** | 3/3 | 3/3 | 720 |

![전후](before_after.png)
![경로](path_overlay.png)
![오차](error_time.png)
![지도](maps.png)
![차이](diff.png)

영상 (4배속, 왼쪽 Isaac, 오른쪽 자라는 SLAM 지도): shadow3_isaac_slam_x4.mp4
- 결론: 원인 맞음. 스캔과 설정을 함께 바꿨으므로 둘의 몫은 나누지 않았다. 가짜 벽은 보이지 않는다 (SLAM 에만 있는 셀은 매퍼가 못 본 복도 벽).
  - odom 은 시뮬레이터의 오차 없는 값이고 그것을 많이 믿는 설정이다. 실제 로봇에서 이만큼 정확하다는 뜻이 아니다.
  - 임무 결과의 차이 (2/3, 시간 초과) 는 SLAM 탓이 아니다. 그림자 모드는 탐색에 아무것도 주지 않고, 시간 초과는 SLAM 을 끈 실행이다. 탐색 자체가 실행마다 달라진다.
  - SLAM 을 켜면 RTF 가 약 0.04~0.05 낮아진다. 하지만 꺼도 0.71 이라 기준 0.75 를 못 넘는다.
""")
open(M+"index.md","w").write(f"""# int4 SLAM 실험 기록

| 번호 | 제목 | 한 줄 결과 |
|---|---|---|
| [E01](E01_shadow1/README.md) | shadow1 전체 주행 | 임무 정상, SLAM 위치 오차 평균 {s['pos_mean_m']} m |
| [E02](E02_match_off/README.md) | 스캔 맞추기 끄기 | 오차 0 → TF · 입력 정상 |
| [E03](E03_params/README.md) | 설정값 비교 | 설정만으로는 2.5 m 아래로 안 내려감 |
| [E04](E04_missed_beams/README.md) | 안 맞은 빔 값 | 한 번 맞출 때 오차 {e['before']:.2f} → {e['after']:.2f} m |
| [E05](E05_flat_corridor/README.md) | 평평한 복도 | 벽을 따라 밀어도 점수가 같음 |
| [E06](E06_lidar_slices/README.md) | 라이다 조각 빠짐 | 스캔의 {J['e6']['any']*100:.0f}% 에서 조각이 빔. 나눠 쏘기는 시뮬레이터만 켰을 때만 효과 (33 → 3%) |
| [E07](E07_slam_lidar/README.md) | SLAM 전용 라이다 | 위치 오차 평균 4.0 → 0.03~0.06 m (3회). RTF 는 0.66 |
| E08 | slam_toolbox 와 RTAB-Map 비교 | 준비 중 (설치 대기) |
| [지도 비교](E00_map_compare/README.md) | 매퍼와 SLAM 지도 | SLAM 벽의 {m['slam_wall_near_mapper_wall_10cm']*100:.1f}% 가 매퍼 벽과 일치 |

센서 기록과 로그는 `~/ares_logs/int4slam/` 에 있고, 커밋하거나 올리지 않는다.
""")
