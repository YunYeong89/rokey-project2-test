import { describe, expect, it } from 'vitest'
import { ROBOT_TOPICS } from '../config/rosNames'
import { yawFromQuaternion } from '../map/mapGeometry'
import { formatGoal, makePoseStamped, yawDeg } from './goalPose'

describe('목표 PoseStamped', () => {
  it('토픽 이름·타입', () => {
    expect(ROBOT_TOPICS.scout.goal).toEqual({ name: '/scout/goal_pose', type: 'geometry_msgs/msg/PoseStamped' })
  })

  it('frame_id "map", 위치, 방향 쿼터니언', () => {
    const m = makePoseStamped({ x: 11.5, y: -6.2, yaw: Math.PI / 2 })
    expect(m.header.frame_id).toBe('map')
    expect(m.header.stamp).toEqual({ sec: 0, nanosec: 0 })
    expect(m.pose.position).toEqual({ x: 11.5, y: -6.2, z: 0 })
    expect(m.pose.orientation.z).toBeCloseTo(Math.SQRT1_2)
    expect(m.pose.orientation.w).toBeCloseTo(Math.SQRT1_2)
    expect(yawFromQuaternion(m.pose.orientation)).toBeCloseTo(Math.PI / 2)
  })

  it('stamp: 시뮬레이션 시각이 있으면 sec/nanosec 로 나눈다', () => {
    expect(makePoseStamped({ x: 0, y: 0, yaw: 0 }, 123.25).header.stamp).toEqual({ sec: 123, nanosec: 250000000 })
    expect(makePoseStamped({ x: 0, y: 0, yaw: 0 }, null).header.stamp).toEqual({ sec: 0, nanosec: 0 })
  })

  it('로그 표기 "(x, y, θ)"', () => {
    expect(formatGoal({ x: 11.5, y: -6.2, yaw: Math.PI / 2 })).toBe('(11.50, -6.20, 90°)')
    expect(formatGoal({ x: -0.001, y: 0, yaw: -Math.PI })).toBe('(0.00, 0.00, 180°)')
    expect(yawDeg(3 * Math.PI / 2)).toBeCloseTo(-90)
  })
})

describe('로봇 목록 (config/robots.ts) → 토픽 · store', () => {
  it('scout · support 순서, 색, 단축키', async () => {
    const { ROBOTS, ROBOT_IDS, robotDef } = await import('../config/robots')
    expect(ROBOT_IDS).toEqual(['scout', 'support'])
    expect(ROBOTS.map((r) => r.key)).toEqual(['1', '2'])
    expect(new Set(ROBOTS.map((r) => r.color)).size).toBe(ROBOTS.length)
    expect(robotDef('support').role).toBe('지원')
  })

  it('로봇마다 /<ns>/odom · plan · plan_status · goal_pose', () => {
    expect(ROBOT_TOPICS.support).toEqual({
      odom: { name: '/support/odom', type: 'nav_msgs/msg/Odometry' },
      plan: { name: '/support/plan', type: 'nav_msgs/msg/Path' },
      planStatus: { name: '/support/plan_status', type: 'std_msgs/msg/String' },
      goal: { name: '/support/goal_pose', type: 'geometry_msgs/msg/PoseStamped' },
    })
    expect(Object.keys(ROBOT_TOPICS)).toEqual(['scout', 'support'])
  })

  it('store: robots · goals · planStatuses 를 로봇마다 따로', async () => {
    const { AresStore } = await import('./store')
    const s = new AresStore()
    expect(Object.keys(s.robots)).toEqual(['scout', 'support'])
    s.goals.support = { x: -10, y: 4, yaw: 0 }
    expect(s.goals.scout).toBeNull()
    s.planStatuses.scout = 'ARRIVED'
    expect(s.planStatuses).toEqual({ scout: 'ARRIVED', support: null })
    s.robots.scout.x = 3
    expect(s.robots.support.x).toBe(0)
  })
})
