/**
 * 로봇 목록. 로봇을 바꾸거나 늘릴 때는 이 파일만 고친다.
 * id = ROS namespace (/<id>/odom, /<id>/plan, /<id>/plan_status, /<id>/goal_pose),
 * 지도 색 · 이름표 · 목표 지정 버튼 · 상태 배지 · 로봇 패널이 모두 이 순서와 값을 따른다.
 * key = 지도에서 목표 받을 로봇을 고르는 단축키.
 */
const DEFAULT_ROBOTS = [
  { id: 'scout', label: 'scout', role: '정찰', color: '#4c9aff', key: '1' },
  { id: 'support', label: 'support', role: '지원', color: '#f2a33a', key: '2' },
] as const

/**
 * 코드를 고치지 않고 이름만 바꾸기: VITE_ROBOTS=robot1,robot2 npm run dev
 * (브리지 --names, launch robots:= 와 같은 순서). 색 · 단축키는 위 기본 순서를 쓰고, 비우면 기본 이름.
 */
const NAMES = String(import.meta.env.VITE_ROBOTS ?? '').split(',').map((n) => n.trim()).filter(Boolean)
if (NAMES.length > DEFAULT_ROBOTS.length || new Set(NAMES).size !== NAMES.length) {
  throw new Error(`VITE_ROBOTS 는 서로 다른 이름 ${DEFAULT_ROBOTS.length} 개까지: ${NAMES.join(',')}`)
}

export const ROBOTS = (NAMES.length
  ? NAMES.map((id, i) => ({ ...DEFAULT_ROBOTS[i], id, label: id, role: `${i + 1}호기` }))
  : DEFAULT_ROBOTS) as unknown as typeof DEFAULT_ROBOTS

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
