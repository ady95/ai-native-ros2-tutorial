import math

from kinematics_basics import rotations as rot
import numpy as np
import pytest


@pytest.mark.parametrize('rpy', [(0.1, 0.2, 0.3), (-1.0, 0.5, 2.5), (3.0, -1.2, -3.0)])
def test_rpy_quat_matrix_round_trip(rpy):
    q = rot.quat_from_rpy(*rpy)
    assert np.allclose(rot.quat_to_matrix(q), rot.rpy_to_matrix(*rpy))
    assert np.allclose(rot.quat_to_rpy(q), rpy)


def test_quaternion_order_is_xyzw():
    # yaw 90°: z축 회전이므로 x, y 성분은 0, w = cos(45°)
    x, y, z, w = rot.quat_from_rpy(0, 0, math.pi / 2)
    assert (x, y) == pytest.approx((0, 0))
    assert z == pytest.approx(math.sqrt(0.5))
    assert w == pytest.approx(math.sqrt(0.5))


def test_gimbal_lock_mixes_roll_and_yaw():
    a = rot.rpy_to_matrix(0.2, math.pi / 2, 0.5)
    b = rot.rpy_to_matrix(0.0, math.pi / 2, 0.3)
    assert np.allclose(a, b)
    roll, pitch, yaw = rot.matrix_to_rpy(a)
    assert roll == 0.0 and pitch == pytest.approx(math.pi / 2) and yaw == pytest.approx(0.3)


def test_negated_quaternion_is_same_rotation():
    q = rot.quat_from_rpy(0.3, -0.4, 1.0)
    assert rot.quat_angle_between(q, tuple(-c for c in q)) == pytest.approx(0, abs=1e-6)


def test_multiply_matches_matrix_product():
    a = rot.quat_from_rpy(0.1, 0.7, -0.4)
    b = rot.quat_from_rpy(-0.5, 0.2, 1.1)
    assert np.allclose(rot.quat_to_matrix(rot.quat_multiply(a, b)),
                       rot.quat_to_matrix(a) @ rot.quat_to_matrix(b))


def test_zero_quaternion_rejected():
    with pytest.raises(ValueError):
        rot.quat_normalize((0, 0, 0, 0))
