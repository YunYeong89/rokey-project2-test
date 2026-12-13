# E19 PC 두 대처럼 나눠 실행
- 실험: `run.py --only` 로 한 PC 에서 두 묶음을 따로 띄워 전체 임무 1번 (배치 A, `--slam on`, 기본 YOLO, 녹화 중). A = sim, filter, mapper, controller, people / B = planner, bridge, nav, slam, web.
- 결과: 완료, 3/3 발견, 잘못 찾음 0, 지원 3/3, 284초, 넘어짐 0, 끼임 0, RTF 0.85 (최저 0.73). SLAM 위치 오차 평균 0.023 / 최대 0.109 m.
- PC 사이를 넘는 양: 추천 구성 1.7 MB/s. 깊이를 쓰는 매퍼 · DWA 를 B 로 보내면 6.7 MB/s 로 4배.
- 결론: 카메라를 쓰는 노드는 모두 시뮬 PC 에 둔다. 자세한 표와 확인할 것은 [MULTI_PC.md](../../MULTI_PC.md).
- 한계: 같은 PC 안이라 네트워크 지연 · 끊김은 없었다. 실제 두 대에서의 확인은 남아 있다.

[영상: 두 묶음으로 나눠 실행한 전체 주행 (Isaac + 웹, 4배속)](https://github.com/YunYeong89/rokey-project2-test/releases/download/int4-night2-20261213/S8_two_sessions_full_run1.mp4)
