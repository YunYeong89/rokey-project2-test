#!/usr/bin/env python3
"""관제 웹 ↔ Nav2 연결 (로봇 하나, 네임스페이스 안에서 실행. launch/nav2_go2.launch.py 가 띄운다).

  goal_pose (PoseStamped)  → navigate 액션 (nav2_msgs/NavigateToPose)
  액션 진행 · 결과          → plan_status (String, TRANSIENT_LOCAL): ares_planning/plan_status.py 와 같은 값

도착 방향: 웹이 보내는 방향을 그대로 쓰면, 앞으로만 걷는 경로 (DUBIN) 가 그 방향을 맞추려고 목표 옆을 크게 돈다.
→ 출발점에서 목표를 보는 방향으로 바꿔 보낸다 (goal checker 도 도착 방향을 보지 않는다).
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


class GoalRelay(Node):
    def __init__(self):
        super().__init__("nav2_goal_relay")
        self.seq, self.xy = 0, None
        self.status = self.create_publisher(String, "plan_status", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.client = ActionClient(self, NavigateToPose, "navigate")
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
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position = msg.pose.position
        yaw = math.atan2(msg.pose.position.y - self.xy[1], msg.pose.position.x - self.xy[0])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.client.send_goal_async(goal).add_done_callback(lambda f: self.on_accept(seq, f.result()))

    def on_accept(self, seq, handle):
        if not handle.accepted:
            self.say(seq, "FAILED", "Nav2 가 목표를 거절함")
            return
        self.say(seq, "FOLLOWING")
        handle.get_result_async().add_done_callback(lambda f: self.on_result(seq, f.result()))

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
