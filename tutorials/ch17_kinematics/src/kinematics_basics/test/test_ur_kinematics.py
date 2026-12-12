import math

from kinematics_basics import ur_kinematics as ur
import numpy as np


def test_zero_configuration():
    # 모든 관절 0: 팔이 -x 방향으로 쭉 뻗는다. x = a2 + a3, y = -(d4 + d6), z = d1 - d5
    t = ur.forward([0.0] * 6)
    assert np.allclose(t[:3, 3], [-0.425 - 0.3922, -0.1333 - 0.0996, 0.1625 - 0.0997])


def test_shoulder_pan_rotates_about_z():
    q = [0.0] * 6
    p0 = ur.forward(q)[:3, 3]
    q[0] = math.pi / 2
    p1 = ur.forward(q)[:3, 3]
    assert np.allclose([p1[0], p1[1], p1[2]], [-p0[1], p0[0], p0[2]])


def test_inverse_reaches_target():
    q_ref = [0.4, -1.2, 1.4, -1.6, -1.4, 0.3]
    target = ur.forward(q_ref)
    q, ok, _ = ur.inverse(target, [0.0, -1.5, 1.5, -1.5, -1.5, 0.0])
    assert ok
    assert np.linalg.norm(ur.pose_error(target, ur.forward(q))) < 1e-5


def test_different_seeds_give_different_solutions():
    target = ur.forward([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
    q1, ok1, _ = ur.inverse(target, [0.3, -1.2, 1.2, -1.5, -1.5, 0.3])
    q2, ok2, _ = ur.inverse(target, [0.0, -0.1, -1.6, 0.1, -1.5, 0.0])
    assert ok1 and ok2
    assert q1[2] > 0 > q2[2]          # 팔꿈치 위(+)와 아래(-) 해


def test_wrist_singularity():
    assert ur.manipulability([0.0, -1.57, 1.57, -1.57, 0.0, 0.0]) < 1e-4
    assert ur.manipulability([0.0, -1.57, 1.57, -1.57, -1.57, 0.0]) > 1e-3
