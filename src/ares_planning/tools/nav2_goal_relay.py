#!/usr/bin/env python3
"""관제 웹 ↔ Nav2 연결 (로봇 하나, 네임스페이스 안에서 실행. launch/nav2_go2.launch.py 가 띄운다).

  goal_pose (PoseStamped)  → navigate 액션 (nav2_msgs/NavigateToPose)
  액션 진행 · 결과          → plan_status (String, TRANSIENT_LOCAL): ares_planning/plan_status.py 와 같은 값

도착 방향: 앞으로만 걷는 경로 (DUBIN) 는 도착 방향까지 맞추려 하므로, 방향을 잘못 주면 길이 있어도 "경로 없음" 이 된다
(예: 문이 동쪽에 난 방에 북쪽을 보고 도착). 이 Nav2 버전에는 "아무 방향이나" 설정이 없다
→ 8 방향으로 경로를 물어 가장 짧은 것을 고른다 (goal checker 는 도착 방향을 보지 않는다).
주행 중 막혀 복구 동작에 들어가면 (그때는 planner 가 쉰다) 새로 본 장애물로 다시 고른다. 길이 하나도 없으면 복구에 맡긴다.
"""
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

_P = ComputePathToPose.Result
PLAN_ERRORS = {getattr(_P, k) for k in ("UNKNOWN", "INVALID_PLANNER", "TF_ERROR", "START_OUTSIDE_MAP", "GOAL_OUTSIDE_MAP",
                                        "START_OCCUPIED", "GOAL_OCCUPIED", "TIMEOUT", "NO_VALID_PATH") if hasattr(_P, k)}


HEADINGS = [math.radians(d) for d in range(0, 360, 45)]
MAX_REPICK = 6            # 목표 하나에서 방향을 다시 고르는 횟수
REPICK_DELAY = 0.8        # 복구가 costmap 을 지운 뒤 라이다 · 카메라가 다시 채울 때까지 [시뮬레이션 s]


def pose_at(point, yaw, stamp):
    p = PoseStamped()
    p.header.frame_id, p.header.stamp, p.pose.position = "map", stamp, point
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def path_length(path):
    q = [(a.pose.position.x, a.pose.position.y) for a in path.poses]
    return sum(math.dist(a, b) for a, b in zip(q, q[1:])) if len(q) > 1 else math.inf


class GoalRelay(Node):
    def __init__(self):
        super().__init__("nav2_goal_relay")
        self.seq, self.xy = 0, None
        self.sent, self.recoveries, self.repicks, self.picking = 0, 0, 0, False
        self.status = self.create_publisher(String, "plan_status", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.client = ActionClient(self, NavigateToPose, "navigate")
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "goal_pose", self.on_goal, 10)
        self.get_logger().info("goal_pose → navigate 준비")

    def on_odom(self, m):
        self.xy = (m.pose.pose.position.x, m.pose.pose.position.y)

    def say(self, seq, text, why=""):
        if seq == self.seq:                     # 새 목표로 바뀐 뒤에 온 옛 결과는 버린다
            self.status.publish(String(data=text))
            self.get_logger().info(f"plan_status: {text} {why}")

    def on_goal(self, msg):
        self.seq += 1
        seq = self.seq
        self.say(seq, "PLANNING", f"({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})")
        if msg.header.frame_id not in ("", "map") or self.xy is None or not self.client.server_is_ready():
            self.say(seq, "FAILED", "frame 이 map 이 아니거나, odom 또는 Nav2 가 아직 준비 안 됨")
            return
        self.point, self.recoveries, self.repicks = msg.pose.position, 0, 0
        yaw = math.atan2(self.point.y - self.xy[1], self.point.x - self.xy[0])
        self.pick(seq, yaw, lambda best: self.send(seq, yaw if best is None else best))     # 없으면 보는 방향으로: Nav2 가 판단

    def pick(self, seq, first, done):
        """도착 방향별 경로를 차례로 물어 가장 짧은 방향을 done(yaw 또는 None) 으로 넘긴다"""
        self.picking, found, todo = True, [], sorted(HEADINGS, key=lambda a: -math.cos(a - first))

        def ask():
            if seq != self.seq:
                return
            if not todo or not self.planner.server_is_ready():
                self.picking = False
                best = min(found, default=(None, None))
                self.get_logger().info(f"도착 방향 {len(found)}/{len(HEADINGS)}개에 길 있음" + (
                    f" → {math.degrees(best[1]):.0f}도, {best[0]:.1f} m" if found else ""))
                done(best[1])
                return
            yaw, g = todo.pop(0), ComputePathToPose.Goal()
            g.goal, g.planner_id = pose_at(self.point, yaw, self.get_clock().now().to_msg()), "GridBased"

            def result(f):
                length = path_length(f.result().result.path)
                if math.isfinite(length):
                    found.append((length, yaw))
                ask()

            def accepted(f):
                if f.result().accepted:
                    f.result().get_result_async().add_done_callback(result)
                else:
                    ask()
            self.planner.send_goal_async(g).add_done_callback(accepted)
        ask()

    def send(self, seq, yaw):
        self.sent += 1
        sent, goal = self.sent, NavigateToPose.Goal()
        goal.pose = pose_at(self.point, yaw, self.get_clock().now().to_msg())
        self.recoveries = 0
        self.client.send_goal_async(goal, feedback_callback=lambda m: self.on_feedback(seq, sent, m.feedback)).add_done_callback(
            lambda f: self.on_accept(seq, sent, f.result()))

    def on_feedback(self, seq, sent, fb):
        if seq != self.seq or sent != self.sent or fb.number_of_recoveries <= self.recoveries:
            return
        self.recoveries = fb.number_of_recoveries
        if self.picking or self.repicks >= MAX_REPICK:
            return
        self.repicks, self.picking = self.repicks + 1, True

        def later():
            self.destroy_timer(timer)
            if seq == self.seq and sent == self.sent:
                yaw = math.atan2(self.point.y - self.xy[1], self.point.x - self.xy[0])
                self.pick(seq, yaw, lambda best: best is not None and sent == self.sent and self.send(seq, best))
            else:
                self.picking = False
        timer = self.create_timer(REPICK_DELAY, later)

    def on_accept(self, seq, sent, handle):
        if sent != self.sent:                   # 방향을 다시 골라 이미 새로 보냈다
            return
        if not handle.accepted:
            self.say(seq, "FAILED", "Nav2 가 목표를 거절함")
            return
        self.say(seq, "FOLLOWING")
        handle.get_result_async().add_done_callback(lambda f: sent == self.sent and self.on_result(seq, f.result()))

    def on_result(self, seq, res):
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            self.say(seq, "ARRIVED")
        else:
            code = int(getattr(res.result, "error_code", 0))
            self.say(seq, "NO_PATH" if code in PLAN_ERRORS else "FAILED", f"error_code {code}")


def main():
    rclpy.init()
    node = GoalRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
