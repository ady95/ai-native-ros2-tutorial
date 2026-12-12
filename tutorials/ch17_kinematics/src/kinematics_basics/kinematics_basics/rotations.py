"""회전 표현 사이의 변환 (numpy만 사용).

- 오일러 각은 ROS 관례인 roll·pitch·yaw = 고정축 X→Y→Z 순서(R = Rz(yaw) Ry(pitch) Rx(roll))
- 쿼터니언은 geometry_msgs/Quaternion과 같은 (x, y, z, w) 순서
"""
import math

import numpy as np


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(roll, pitch, yaw):
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def matrix_to_rpy(r):
    """회전 행렬 → (roll, pitch, yaw). pitch가 ±90°이면 roll을 0으로 두고 yaw에 몰아 준다."""
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(abs(pitch) - math.pi / 2) < 1e-9:      # 짐벌 락: roll과 yaw를 구분할 수 없다
        roll = 0.0
        yaw = math.atan2(-r[0, 1], r[1, 1])
    else:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    return roll, pitch, yaw


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def quat_to_matrix(q):
    x, y, z, w = quat_normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_to_rpy(q):
    return matrix_to_rpy(quat_to_matrix(q))


def quat_normalize(q):
    n = math.sqrt(sum(c * c for c in q))
    if n < 1e-12:
        raise ValueError('길이가 0인 쿼터니언은 회전을 나타내지 않습니다')
    return tuple(c / n for c in q)


def quat_multiply(a, b):
    """Return a ⊗ b: 먼저 b, 그다음 a만큼 회전(행렬 곱 Ra @ Rb와 같다)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quat_angle_between(a, b):
    """두 쿼터니언이 나타내는 회전 사이의 각도(rad). q와 -q는 같은 회전이다."""
    d = abs(sum(x * y for x, y in zip(quat_normalize(a), quat_normalize(b))))
    return 2 * math.acos(min(1.0, d))


def yaw_from_quat(q):
    """평면 로봇에서 자주 쓰는 yaw만 꺼내기."""
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
