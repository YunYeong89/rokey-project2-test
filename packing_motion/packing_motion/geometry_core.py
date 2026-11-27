"""회전·변환 도구 (numpy). geometry.py와 gripper.py가 함께 씁니다."""

import math

import numpy as np


# ---------------------------------------------------------------- 회전

def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(rpy_deg):
    """고정축 roll(x) → pitch(y) → yaw(z) (URDF rpy와 같음)."""
    roll, pitch, yaw = rpy_deg
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def matrix_to_quat(m):
    """3x3 회전 행렬 → (x, y, z, w), w >= 0."""
    m = np.asarray(m, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = 2.0 * math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return tuple(float(v) for v in (q if q[3] >= 0 else -q))


def quat_to_matrix(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def zyz_to_matrix(zyz_deg):
    """두산 posx 회전 (rx, ry, rz) = Rz(rx) · Ry(ry) · Rz(rz)."""
    a, b, c = zyz_deg
    return rot_z(a) @ rot_y(b) @ rot_z(c)


def matrix_to_zyz(m, eps=1e-9):
    """3x3 → ZYZ 오일러 (deg). ry가 0 또는 180일 때(특이점)는 rz = 0으로 둡니다."""
    m = np.asarray(m, dtype=float)
    b = math.acos(max(-1.0, min(1.0, m[2, 2])))
    if math.sin(b) > eps:
        a = math.atan2(m[1, 2], m[0, 2])
        c = math.atan2(m[2, 1], -m[2, 0])
    elif m[2, 2] > 0:
        a, c = math.atan2(m[1, 0], m[0, 0]), 0.0
    else:
        a, c = math.atan2(-m[1, 0], -m[0, 0]), 0.0
    return [math.degrees(a), math.degrees(b), math.degrees(c)]


def transform(position, rotation):
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = position
    return t


def pose_of(t):
    """4x4 → (position tuple, quat tuple)."""
    return tuple(float(v) for v in t[:3, 3]), matrix_to_quat(t[:3, :3])


def pose_matrix(position, quat):
    return transform(position, quat_to_matrix(quat))
