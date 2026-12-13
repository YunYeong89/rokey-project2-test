# int4 에서 바꾼 웹 (ui_web)

원본 (main 의 ui_web) 과 다른 점만 적는다.

## 2026-12-13 지도 칸에 SLAM 지도 보기
- 지도 칸 오른쪽 아래에 [매퍼 지도 | SLAM 지도] 버튼. 기본은 매퍼 지도 (`/map`), SLAM 지도는 `/slam/map`.
- 주소에 `?map=slam` 을 붙이면 SLAM 지도로 시작한다.
- 보기만 바뀐다. 로봇이 쓰는 지도와 탐색은 그대로다. 단, SLAM 지도를 보는 동안 [목표 지정] 의 벽 검사도 SLAM 지도로 한다.
- 고른 지도 하나만 구독한다. SLAM 지도는 자주 오므로 첫 장만 이벤트 목록에 남긴다.
- SLAM 지도는 `--slam shadow` 로 켰을 때만 나온다.
- 바꾼 파일: `src/config/mapSource.ts` (새 파일, 시험 포함), `src/config/rosNames.ts`, `src/ros/store.ts`, `src/ros/rosClient.ts`, `src/components/MapCanvas.tsx`, `src/App.tsx`.
- 다시 빌드: `cd ui_web && npm run build` (`dist` 는 커밋하지 않는다).

## 2026-12-13 밤: 지도 단추 이름
- [매퍼 지도] → [주행 지도]. `--slam on` 에서는 이 지도가 매퍼 지도가 아니라 SLAM 지도 + 깊이 장애물이다. 토픽 (`/map`) 과 동작은 그대로.
- [SLAM 지도] 는 `--slam on` 에서도 나온다 (`/slam/map` 을 매퍼 노드가 그대로 전달).
- 바꾼 파일: `src/config/mapSource.ts`
