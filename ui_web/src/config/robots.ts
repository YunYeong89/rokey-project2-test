/**
 * 로봇 목록. 로봇을 바꾸거나 늘릴 때는 이 파일만 고친다.
 * id = ROS namespace (/<id>/odom, /<id>/plan, /<id>/plan_status, /<id>/goal_pose),
 * 지도 색 · 이름표 · 목표 지정 버튼 · 상태 배지 · 로봇 패널이 모두 이 순서와 값을 따른다.
 * key = 지도에서 목표 받을 로봇을 고르는 단축키.
 */
export const ROBOTS = [
  { id: 'scout', label: 'scout', role: '정찰', color: '#4c9aff', key: '1' },
  { id: 'support', label: 'support', role: '지원', color: '#f2a33a', key: '2' },
] as const

export type RobotDef = (typeof ROBOTS)[number]
export type RobotId = RobotDef['id']

export const ROBOT_IDS: readonly RobotId[] = ROBOTS.map((r) => r.id)

export function robotDef(id: RobotId): RobotDef {
  const r = ROBOTS.find((d) => d.id === id)
  if (!r) throw new Error(`모르는 로봇: ${id}`)
  return r
}

/** id 마다 같은 값으로 채운 객체 (store 초기값 등) */
export function perRobot<T>(make: (id: RobotId) => T): Record<RobotId, T> {
  return Object.fromEntries(ROBOT_IDS.map((id) => [id, make(id)])) as Record<RobotId, T>
}
