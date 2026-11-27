"""OnRobot RG2 모델 (ROS 없이 numpy만): 손가락 관절각 ↔ 벌림 폭, 부품 자세, 손가락 끝(TCP) 위치.

메시와 관절 구조는 onrobot-ros2 (MIT, meshes/rg2/README.md)의 onrobot_rg2_model_macro.xacro를 따릅니다.
- RG2 base 좌표: z = 장착면에서 손가락 쪽, 손가락은 base y축으로 벌어짐.
- 평행 링크: outer knuckle이 finger_joint θ만큼 돌면 inner finger가 -θ 돌아 손가락 면이 평행을 유지합니다.
- 벌림 폭 = 두 inner finger 메시 안쪽 면 사이 거리, 손가락 끝 = 두 손가락의 가장 낮은 점(base z 최대) 높이.
  둘 다 메시에서 θ 표로 계산합니다. onrobot-ros2 제어 코드의 폭 공식(widthToJointValue)은 이 메시 간격보다
  8.7 mm 넓고 높이 공식은 손가락 끝보다 26 mm 짧아 화면·충돌과 맞지 않으므로 쓰지 않습니다.
- link_6 → RG2 base 장착: gripper_model.mount_rpy_deg, mount_offset_mm ("auto"면 기준 폭에서 손가락 끝이
  grip.tcp_offset_mm과 정확히 같아지도록 계산).
"""

from functools import lru_cache
import math
import os

import numpy as np

from packing_motion.geometry_core import rot_x, rot_z, rpy_to_matrix, transform
from packing_motion.mesh_io import read_stl

PARTS = ("base_link", "outer_knuckle", "inner_knuckle", "inner_finger")


def default_mesh_dir():
    """설치된 share/packing_motion/meshes/rg2, 없으면 소스 트리의 meshes/rg2."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("packing_motion"), "meshes", "rg2")
        if os.path.isdir(path):
            return path
    except Exception:  # ROS 없이 (pytest)
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "meshes", "rg2")


def _translate(xyz):
    return transform(np.asarray(xyz, float), np.eye(3))


class Rg2Model:
    def __init__(self, model_cfg, tcp_offset_mm):
        self.cfg = model_cfg
        self.mesh_dir = model_cfg.get("mesh_dir") or default_mesh_dir()
        joints = model_cfg["joints_m"]
        self.outer_xyz = np.asarray(joints["outer_knuckle"], float)
        self.inner_knuckle_xyz = np.asarray(joints["inner_knuckle"], float)
        self.finger_xyz = np.asarray(joints["inner_finger"], float)
        self.limits = tuple(model_cfg["finger_joint_limits_rad"])
        self.collision = {p: read_stl(os.path.join(self.mesh_dir, "collision", p + ".stl")) for p in PARTS}

        # θ 표: 폭(mm)과 손가락 끝 높이(m, RG2 base z). 폭은 θ가 커질수록 줄어듦.
        finger = self.collision["inner_finger"][0]
        self.table_theta = np.linspace(self.limits[0], self.limits[1], 400)
        widths, tips = [], []
        for th in self.table_theta:
            poses = self.part_poses_base(th)
            left = finger @ poses["left_inner_finger"][:3, :3].T + poses["left_inner_finger"][:3, 3]
            right = finger @ poses["right_inner_finger"][:3, :3].T + poses["right_inner_finger"][:3, 3]
            widths.append((right[:, 1].min() - left[:, 1].max()) * 1000.0)
            tips.append(max(left[:, 2].max(), right[:, 2].max()))
        self.table_width, self.table_tip = np.array(widths), np.array(tips)
        self.max_width, self.min_width = float(self.table_width[0]), float(max(self.table_width[-1], 0.0))

        # link_6 → RG2 base
        self.mount_rotation = rpy_to_matrix(model_cfg["mount_rpy_deg"])
        tcp = np.asarray(tcp_offset_mm, float) / 1000.0
        ref = self.tip_height(model_cfg["tcp_reference_width_mm"])
        auto = self.mount_rotation @ np.array([0.0, 0.0, -ref]) + tcp
        offset = model_cfg.get("mount_offset_mm", "auto")
        if offset in (None, "auto"):
            mount = auto
        else:
            mount = np.asarray(offset, float) / 1000.0
            if np.linalg.norm(mount - auto) > model_cfg["mount_tolerance_mm"] / 1000.0:
                raise ValueError(
                    f"gripper_model.mount_offset_mm {np.round(mount * 1000, 1).tolist()} puts the fingertips "
                    f"(at {model_cfg['tcp_reference_width_mm']} mm) away from grip.tcp_offset_mm; use "
                    f"{np.round(auto * 1000, 1).tolist()} or 'auto', or change tcp_offset_mm")
        self.mount = transform(mount, self.mount_rotation)

    # ------------------------------------------------------------ 폭 ↔ 각도

    def clamp_width(self, width_mm):
        return float(min(max(width_mm, self.min_width), self.max_width))

    def angle_for_width(self, width_mm):
        w = self.clamp_width(width_mm)
        return float(np.interp(w, self.table_width[::-1], self.table_theta[::-1]))

    def width_for_angle(self, theta):
        return float(np.interp(theta, self.table_theta, self.table_width))

    def tip_height(self, width_mm):
        """RG2 base z (m) of the fingertips at this opening."""
        return float(np.interp(self.angle_for_width(width_mm), self.table_theta, self.table_tip))

    # ------------------------------------------------------------ 자세

    def part_poses_base(self, theta):
        """{부품 이름: RG2 base 기준 4x4} (xacro 관절 순서와 같음)."""
        d = math.degrees(theta)
        poses = {"base_link": np.eye(4)}
        for side, flip in (("left", np.eye(3)), ("right", rot_z(180))):
            sign = 1.0 if side == "left" else -1.0
            base = transform(np.zeros(3), flip)
            outer_origin = self.outer_xyz * [1, sign, 1] if side == "right" else self.outer_xyz
            outer = _translate(outer_origin) @ base @ transform(np.zeros(3), rot_x(-d))
            knuckle_origin = self.inner_knuckle_xyz * [1, sign, 1] if side == "right" else self.inner_knuckle_xyz
            knuckle = _translate(knuckle_origin) @ base @ transform(np.zeros(3), rot_x(-d))
            finger = outer @ _translate(self.finger_xyz) @ transform(np.zeros(3), rot_x(d))
            poses[f"{side}_outer_knuckle"], poses[f"{side}_inner_knuckle"] = outer, knuckle
            poses[f"{side}_inner_finger"] = finger
        return poses

    def part_poses(self, width_mm):
        """{부품 이름: link_6 기준 4x4} at this opening."""
        return {name: self.mount @ pose for name, pose in self.part_poses_base(self.angle_for_width(width_mm)).items()}

    @staticmethod
    def mesh_name(part):
        """left_inner_finger → inner_finger (메시 파일 이름)."""
        return part.split("_", 1)[1] if part.startswith(("left_", "right_")) else part

    def fingertip_offset(self, width_mm):
        """link_6 → 손가락 끝(TCP) 4x4. 회전은 없음 (TCP 축 = link_6 축)."""
        return _translate(self.mount[:3, :3] @ [0.0, 0.0, self.tip_height(width_mm)] + self.mount[:3, 3])

    def opening_axis(self):
        """손가락이 벌어지는 방향 (link_6 좌표 단위 벡터)."""
        return self.mount_rotation @ np.array([0.0, 1.0, 0.0])

    def collision_vertices(self, width_mm):
        """모든 충돌 메시 꼭짓점 (link_6 좌표, m)."""
        out = []
        for part, pose in self.part_poses(width_mm).items():
            vertices = self.collision[self.mesh_name(part)][0]
            out.append(vertices @ pose[:3, :3].T + pose[:3, 3])
        return np.vstack(out)


@lru_cache(maxsize=8)
def _cached(key):
    import json
    model_cfg, tcp = json.loads(key)
    return Rg2Model(model_cfg, tcp)


def gripper_model(cfg):
    """설정 → Rg2Model (같은 설정이면 다시 만들지 않음)."""
    import json
    return _cached(json.dumps([cfg["gripper_model"], cfg["grip"]["tcp_offset_mm"]], sort_keys=True))
