"""계획 JSON 파일을 /execute_packing_plan으로 보내고 결과를 출력합니다.
  ros2 run packing_motion send_plan <plan.json>   (실험 기록 파일 experiment_*.json도 가능)
진행 상황(/packing_status)을 함께 출력합니다. 성공하면 종료 코드 0."""

import argparse
import json
import sys

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from packing_motion_interfaces.srv import ExecutePackingPlan


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("plan", help="plan JSON file")
    parser.add_argument("--service", default="/execute_packing_plan")
    parser.add_argument("--status-topic", default="/packing_status")
    parser.add_argument("--timeout", type=float, default=900.0, help="seconds to wait for the whole plan")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    with open(args.plan) as f:
        text = f.read()

    rclpy.init()
    node = rclpy.create_node("packing_send_plan")
    node.create_subscription(String, args.status_topic, lambda m: print(f"  status {m.data}", flush=True), 10)
    client = node.create_client(ExecutePackingPlan, args.service)
    if not client.wait_for_service(timeout_sec=10.0):
        print(f"{args.service} is not available (is executor.launch.py running?)", file=sys.stderr)
        sys.exit(2)
    future = client.call_async(ExecutePackingPlan.Request(plan_json=text))
    rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
    if not future.done():
        print(f"no answer within {args.timeout:.0f} s", file=sys.stderr)
        sys.exit(3)
    result = future.result()
    print(f"success: {result.success}\nmessage: {result.message}")
    for item in json.loads(result.results_json or "[]"):
        print(f"#{item['sequence']} {item['item_id']}: {'ok' if item['ok'] else 'FAILED'}")
        for step in item["steps"]:
            print(f"    {step['step']:<14} {'ok' if step['ok'] else 'FAILED':<6} {step['message']}")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if result.success else 1)


if __name__ == "__main__":
    main()
