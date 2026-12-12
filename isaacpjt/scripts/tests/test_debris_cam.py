"""잔해 골라 치우기 · 카메라 로봇 고르기 (Isaac 없이)."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from debris_filter import is_low, parse_list  # noqa: E402
from go2_multi_core import CamSelector  # noqa: E402


def st(task):
    return json.dumps({"robot1": {"task": "EXPLORING"}, "robot2": {"task": task}})


def test_list_and_low():
    assert parse_list("# 머리말\n/World/Disaster/Chunks/a  # 0.2 m\n\n/World/Disaster/Chunks/b\n") == [
        "/World/Disaster/Chunks/a", "/World/Disaster/Chunks/b"]
    assert is_low(0.06, 0.16, 0.101) and not is_low(-0.05, 0.12, 0.10) and is_low(-0.3, 0.09, 0.10)


def test_cam_follows_support_until_home_twice():
    c = CamSelector("robot2")
    for _ in range(2):
        c.on_robot_status(st("HOME"))
        assert c.target == 0
        c.on_state("DISPATCH_R2")
        c.on_robot_status(st("HOME"))            # 출동 직전 상태가 늦게 와도 돌아가지 않는다
        assert c.target == 1
        c.on_robot_status(st("DISPATCHING"))
        c.on_state("DELIVERING")
        c.on_state("SEARCHING")                  # 복귀 중에 이미 탐색 상태
        c.on_robot_status(st("RETURNING"))
        assert c.target == 1
        c.on_robot_status(st("HOME"))
        assert c.target == 0


def test_cam_back_on_mission_end_and_bad_json():
    c = CamSelector("robot2")
    c.on_state("DISPATCH_R2")
    c.on_robot_status("xx")
    c.on_robot_status("{}")
    assert c.target == 1
    c.on_state("DONE")
    assert c.target == 0
