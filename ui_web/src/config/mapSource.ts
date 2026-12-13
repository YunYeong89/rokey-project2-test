/** 지도 칸에 보여 줄 지도. mapper = 로봇이 주행에 쓰는 지도 (/map: 매퍼 지도, --slam on 이면 SLAM + 깊이 장애물), slam = slam_toolbox 지도 (/slam/map) */
export type MapSource = 'mapper' | 'slam'

export const MAP_SOURCE_LABEL: Record<MapSource, string> = { mapper: '주행 지도', slam: 'SLAM 지도' }

/** URL 파라미터 ?map=slam 이면 SLAM 지도로 시작, 아니면 매퍼 지도 */
export function resolveMapSource(search: string): MapSource {
  return new URLSearchParams(search).get('map') === 'slam' ? 'slam' : 'mapper'
}
