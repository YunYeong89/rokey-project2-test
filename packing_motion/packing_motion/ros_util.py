"""ROS 노드들이 함께 쓰는 작은 도구: 설정 읽기, future 대기, Pose 메시지 변환."""

import copy
import os
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
import yaml


def default_config_path():
    return os.path.join(get_package_share_directory("packing_motion"), "config", "packing.yaml")


def load_config(path=None, overrides=None):
    """YAML 설정 → dict. overrides는 {"dry_run": True, "gripper.mock": True} 같은 점 경로 → 값 (None은 무시)."""
    with open(path or default_config_path()) as f:
        cfg = yaml.safe_load(f)
    cfg = copy.deepcopy(cfg)
    for key, value in (overrides or {}).items():
        if value is None:
            continue
        node = cfg
        *parents, leaf = key.split(".")
        for p in parents:
            node = node.setdefault(p, {})
        node[leaf] = value
    return cfg


def parse_bool(text):
    """런치 인자 문자열 → True / False / None('' 또는 'config' = 설정 파일 값 사용)."""
    text = str(text).strip().lower()
    if text in ("", "config", "none"):
        return None
    if text in ("true", "1", "yes", "on"):
        return True
    if text in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"not a boolean: {text!r}")


def wait_future(future, timeout_s):
    """다른 스레드의 executor가 future를 끝낼 때까지 기다립니다 (서비스 콜백 안에서 써도 교착 없음).
    시간 안에 끝나면 결과, 아니면 None."""
    deadline = time.monotonic() + timeout_s
    while not future.done():
        if time.monotonic() > deadline:
            return None
        time.sleep(0.005)
    return future.result()


def pose_msg(position, quat_xyzw):
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = (float(v) for v in position)
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = (float(v) for v in quat_xyzw)
    return msg


def pose_tuple(msg):
    p, q = msg.position, msg.orientation
    return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
