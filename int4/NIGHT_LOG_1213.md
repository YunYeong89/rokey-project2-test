# 밤샘 작업 보고 (2026-12-13 밤 ~ 12-14 새벽)

**한 줄**: 사람과 로봇 자리를 무작위로 바꾼 20번 중 19번 임무를 끝냈고, 사람 60명 중 59명을 찾았다. 시킨 단계는 모두 했고, 머리 카메라는 너무 느려 쓰지 않기로 했다.

## 1. 평가표 항목별로 채운 숫자
설정은 추천 설정 (3절)이고, 씨앗 1 ~ 10 만 보급로봇 빼내기가 꺼져 있었다 (그때는 아직 없었다). 씨앗 1 ~ 20 을 한 번씩 돌려 실패까지 모두 넣었다. `±` 는 표준편차. 모두 시뮬레이션 값이다.

### 통합: 랜덤 스폰, 정량 검증 ([E27](slam_records/E27_seeds/README.md))
| 항목 | 값 |
|---|---|
| 무작위 배치 시험 | 20번 (사람 자리 · 자세, 로봇 출발 자리가 매번 다름. 같은 씨앗 = 같은 배치) |
| 임무 완료 | **19 / 20** |
| 찾은 사람 | **59 / 60** (서기 27/28, 옆으로 누움 14/14, 엎드림 18/18) |
| 임무 시간 (완료한 19번) | 276 ± 90 s (148 ~ 461) |
| 첫 사람 / 마지막 사람 발견 | 10 ± 9 s / 104 ± 48 s |
| 물자 전달 | 후보 80개 중 76개에 도착, 발견부터 도착까지 68 ± 59 s (15초 자동 승인 대기 포함) |
| 지도 / 카메라 탐색 비율 | 98.7 ± 0.9% / 99.6 ± 0.4% |
| 90% 탐색까지 (지도 / 카메라) | 135 ± 43 s / 130 ± 34 s |
| 넘어짐 | 0번 |
| 두 로봇 최소 거리 (중심) | 평균 0.98 m, **가장 가까움 0.35 m** (몸이 맞닿을 만큼) |
| SLAM 위치 오차 | 평균 0.029 m, 가장 큼 0.237 m |
| 시뮬 속도 (RTF) 평균 / 최저 | 0.86 / 0.82 (기준 0.75) |

### AI 비전 ([E28](slam_records/E28_yolo/README.md), [E29](slam_records/E29_position/README.md))
| 항목 | 기본 yolo11n | 미세조정 (추천) |
|---|---|---|
| mAP50 (새 그림 300장, 사람 309명) | 0.22 | **0.72** |
| mAP50-95 | 0.13 | 0.39 |
| 정밀도 / 재현율 | 0.67 / 0.17 | 0.82 / 0.66 |
| 재현율: 서기 / 옆으로 누움 / 엎드림 | 0.43 / 0.05 / 0.03 | 0.80 / 0.64 / 0.48 |

| 항목 | 값 |
|---|---|
| 찾은 사람 좌표 오차 (무작위 20번) | 평균 0.17 m, 최대 0.39 m (1.2 m 안에 든 59명) |
| 후보 173개로 본 좌표 오차 | 평균 0.18 m. 0.5 m 넘은 9번 중 7번은 사람 앞 물체의 거리를 읽은 것 |
| 잘못 찾은 후보 | 한 임무에 1.05 ± 1.1 개 (0 ~ 3) |

주: 못 찾은 1명 (씨앗 8, 서 있는 사람) 은 화면에서는 찾았지만 좌표가 1.39 m 어긋나 "못 찾음" 으로 세었다.

## 2. 단계별 한 줄 결과
| 단계 | 결과 |
|---|---|
| [E11](slam_records/E11_rtf_after_reboot/README.md) 재부팅 뒤 속도 | RTF 0.70 → 0.82 |
| [E12](slam_records/E12_bounds_and_phantom/README.md) 범위 이탈 · 긴 탐색 | 길의 경계와 가짜 벽을 고침. 임무 178초 |
| [E13](slam_records/E13_lidar1_full/README.md) robot1 광선 라이다 | RTF 0.80 → 0.87. 기본값으로 바꿈 |
| [E14](slam_records/E14_slam_on/README.md) SLAM 지도로 실제 주행 | 3번 모두 3/3 완료, 위치 오차 최대 0.07 m |
| [E15](slam_records/E15_missed_person/README.md) 놓친 사람 | 두 방향에서 다시 보러 가게 고침 |
| [E16](slam_records/E16_people_yolo/README.md) 누운 사람 | 보이는 누운 사람 214명 중 기본 24, 미세조정 193 |
| [E17](slam_records/E17_random_places/README.md) 무작위 사람 자리 | 18/18 찾음, 잘못 찾음 5 |
| [E18](slam_records/E18_repro/README.md) 새로 받아 실행 | 빈 폴더에서 빌드 · 실행 됨 |
| [E19](slam_records/E19_two_sessions/README.md) PC 두 대처럼 나누기 | 한 PC 안의 두 묶음으로 3/3, 284초. **실제 PC 두 대는 못 함** (한 대뿐) |
| E20 Nav2 로 탐색 | DWA 160 · 227초, Nav2 404 · 289초 (속도 한도가 1.0 과 0.6 m/s 로 다름). DWA 유지 |
| [E21](slam_records/E21_state_topics/README.md) 관절 · IMU 토픽 | 켜도 느려지지 않음. 추정기는 만들지 않음 |
| [E22](slam_records/E22_head_cam/README.md) 머리 카메라 | RTF 가 0.16 떨어져 중단 (기준 0.05) |
| [E23](slam_records/E23_launch/README.md) launch 파일 | 한 묶음 223초, 두 묶음 235초, 모두 3/3 |
| [E24](slam_records/E24_escape/README.md) 몸 빼기가 범위를 지키게 | 막혔던 26곳을 계산: 밖으로 나감 18 → 0 |
| [E25](slam_records/E25_side/README.md) 옆 사람 지나침 (작업 13) | 지나침 15/38 → 120도 카메라 8/33. 추천 |
| [E26](slam_records/E26_wall/README.md) 한쪽 벽 탐색 (작업 14) | 한 배치는 빨라지고 (262 → 207초) 한 배치는 느려짐 (257 → 312초). 권하지 않음 |
| [E27](slam_records/E27_seeds/README.md) 무작위 배치 (작업 15) | 씨앗 1 ~ 10: 9/10. 새 씨앗 11 ~ 20: 10/10 |
| [E28](slam_records/E28_yolo/README.md) YOLO 평가 (작업 16) | mAP50 0.22 → 0.72 |
| [E29](slam_records/E29_position/README.md) 좌표 정확도 (작업 17) | 평균 0.18 m. 새 계산법은 확인 자료에서 나빠져 (0.30 → 0.47) 쓰지 않음 |

**못 한 것**
- 한쪽 벽 탐색을 Nav2 로도 해 보기: 못 함. DWA 에서 이득이 없었고 Nav2 탐색은 채택하지 않아서 뺐다.
- 실제 PC 두 대, 창을 띄운 RViz, Isaac 설치부터의 재현: 못 함. 장비가 없거나 sudo 가 필요하다.
- E20 브랜치 (`feature/int4-nav2explore`) 합치기: 안 함. 채택하지 않은 방식이고 코드가 4곳에서 부딪힌다.

## 3. 추천 설정
```bash
INT4_NAV_GUARD=1 INT4_SUPPLY_ESCAPE=1 ros2 launch ares_bringup full_mission.launch.py slam:=on yolo:=finetuned side:=fov120
```
| 항목 | 추천 | 이유 |
|---|---|---|
| 라이다 | 두 로봇 모두 광선 (`ray`, 기본값) | RTF 0.80 → 0.87, 조각이 안 빠짐 |
| SLAM | `slam:=on` (launch 기본값) | 무작위 20번에서 위치 오차 평균 0.029 m |
| YOLO | `yolo:=finetuned` (입력 640). **기본값은 아직 `base`** | 누운 사람은 기본 모델로 거의 못 찾음 |
| 카메라 | `side:=fov120`. 기본은 꺼짐 | 옆 사람을 덜 놓치고 느려지지 않음 |
| `INT4_NAV_GUARD=1` | 켜기. 기본은 꺼짐 | 씨앗 11 에서 켜지다 멈춘 Nav2 를 실제로 살림 |
| `INT4_SUPPLY_ESCAPE=1` | 켜기. 기본은 꺼짐 | 갇힌 보급로봇을 빼냄 (같은 자리 시험 1번: 물자 전달 0 → 3번) |

미세조정 가중치는 커밋하지 않았다. 받는 법은 [RUN_INT4.md](../RUN_INT4.md).

## 4. 지난밤 (12/12) 과 비교
| | 지난밤 최종 4번 | 오늘 추천 설정 20번 |
|---|---|---|
| 위치 | 시뮬레이터 정답 | **SLAM 으로 스스로 계산** |
| 배치 | 사람 자리 4종, 모두 서 있음 | 무작위 20종, 누운 사람 포함, 출발 자리도 무작위 |
| 완료 | 4 / 4 | 19 / 20 |
| 찾은 사람 | 12 / 12 | 59 / 60 |
| 잘못 찾음 (한 임무) | 0.25 | 1.05 |
| 임무 시간 | 297 s (238 ~ 365) | 276 s (148 ~ 461, 완료한 것) |
| 넘어짐 | 0 | 0 |
| RTF 평균 | 0.82 | 0.86 |

조건이 오늘이 더 어려워 시간과 개수를 그대로 견줄 수는 없다. 같은 조건에서 잰 것은 2절의 RTF 와 E25 · E26 이다. 잘못 찾는 일은 늘었다.

## 5. 확인해 주세요
**결정이 필요한 것**
1. 추천 설정 네 가지 (미세조정 YOLO, 120도 카메라, 감시, 빼내기) 를 기본값으로 바꿀지. 120도는 실제 로봇에 넓은 렌즈가 있어야 한다.
2. 잘못 찾은 후보 줄이기. 신뢰도 기준을 0.6 으로 올리면 새 자료에서 잘못 찾은 것이 10 → 5 로 줄지만 **진짜 사람도 30 → 25** 로 준다. 올리지 않았다. 카트, 선반, 의자, 유리창 사진을 "사람 아님" 으로 다시 학습하는 쪽을 권한다.
3. `--yolo finetuned` 가중치를 어디에 둘지 (지금은 test1 브랜치에서 꺼내 쓴다).

**남은 문제**
4. 좁은 길에서 두 로봇이 0.35 m 까지 붙는다 (씨앗 1). 실제 로봇이라면 부딪힌다.
5. 보급로봇이 40 ~ 60초 제자리에 걸린 일이 두 번 있었다 (씨앗 15, 16). 스스로 풀렸고, 빼내기는 일어나지 않았다. 무엇에 걸렸는지는 모른다.
6. 씨앗 3 은 보급로봇이 갇혀 시간 초과였다. 빼내기를 켜고 다시 돌리니 완료됐지만 그때는 갇히지 않아, 고쳐졌다는 증거는 같은 자리 시험 1번뿐이다.
7. 사람 앞에 물체가 있으면 좌표가 1 m 넘게 어긋날 수 있다.
8. 미세조정 모델은 같은 건물, 같은 사람 모델로만 평가했다. 다른 건물이나 실제 사람은 모른다.
9. 광선 라이다는 잡음이 없다. 실제 라이다에서는 SLAM 오차가 더 클 것이다.
10. 창을 띄우면 RTF 가 약 0.45 로 떨어진다. 발표 때 주의.
11. 원본 제한 시간 180초로는 모자란다. 시험은 600초로 했다.

**알려 둘 것**
12. 내가 실수로 `feature/int4-sidecheck` 를 개인 저장소 (rokey-project2-test, 비공개) 에도 한 번 올렸다. 지우지 않았다. 필요 없으면 지워 달라.
13. 원격 브랜치 4개 삭제는 맥북 세션 일이라 손대지 않았다.

## 6. 영상과 그림
모두 개인 저장소 Release (비공개, 로그인 필요): https://github.com/YunYeong89/rokey-project2-test/releases/tag/int4-night2-20261213

먼저 볼 것 (Isaac + 웹, 4배속):
- [무작위 배치 대표 (씨앗 2)](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/E27_seed2_full_run1.mp4) · [오래 걸린 주행 (씨앗 1)](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/E27_seed1_full_slow_run1.mp4) · [두 로봇이 너무 붙은 장면](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/E27_seed1_robots_too_close.mp4)
- [120도 카메라](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/E25_fov120_full_run1.mp4) · 옆 사람 [지나침](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/E25_pass_by_side_before.mp4) / [찾음](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/E25_found_fov120_after.mp4)
- [한쪽 벽 탐색](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/E26_one_side_A_full_run1.mp4) · [launch 두 묶음](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/S12_launch_two_sessions.mp4)

씨앗 11 ~ 20 은 숫자를 재는 주행이라 녹화하지 않았다. 나머지 영상과 그림은 각 기록 문서에 있다 ([목록](slam_records/index.md)).

![탐색 비율](slam_records/E27_seeds/curve.png)
![YOLO 가 잘못 잡은 것](slam_records/E28_yolo/false.jpg)

## 7. 브랜치
- **`feature/int4-bench`**: 오늘 결과가 다 들어 있는 최신 브랜치 (E20 코드만 빼고). 마지막 커밋은 이 보고서를 넣은 커밋이다. 씨앗 11 ~ 20 을 잰 코드와 지금 코드는 같다 (그 뒤로는 문서와 분석 도구만 바뀜).
- 단계별 브랜치: `feature/int4-slam`, `feature/int4-people` (PR #5), `feature/int4-sidecheck`, `feature/int4-wallside`, `feature/int4-nav2explore` (합치지 않음)
- main, test1, feature/int4-test1-2robots 에는 커밋하지 않았고 force push 도 하지 않았다.
- 웹에서 바꾼 것: [WEB_CHANGES.md](WEB_CHANGES.md)
