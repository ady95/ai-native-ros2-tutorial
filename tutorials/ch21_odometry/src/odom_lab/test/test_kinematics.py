import math

import pytest

from odom_lab.kinematics import error, integrate, normalize, relative, wheel_step
from odom_lab.odom_accuracy import plan


def test_straight():
    ds, dth = wheel_step(0.1, 0.1, 0.287)
    assert (ds, dth) == (0.1, 0.0)


def test_spin_in_place():
    # 두 바퀴가 반대로 같은 거리를 돌면 제자리 회전
    ds, dth = wheel_step(-0.287 * math.pi / 4, 0.287 * math.pi / 4, 0.287)
    assert ds == pytest.approx(0.0)
    assert dth == pytest.approx(math.pi / 2)


def test_quarter_circle_by_small_steps():
    # 반지름 1 m 원의 1/4을 작은 스텝으로 적분하면 (1, 1, 90도)에 도착
    pose, b = (0.0, 0.0, 0.0), 0.287
    n, arc = 1000, math.pi / 2
    for _ in range(n):
        d = arc / n
        ds, dth = wheel_step(d * (1 - b / 2), d * (1 + b / 2), b)
        pose = integrate(pose, ds, dth)
    assert pose[0] == pytest.approx(1.0, abs=1e-4)
    assert pose[1] == pytest.approx(1.0, abs=1e-4)
    assert pose[2] == pytest.approx(math.pi / 2, abs=1e-6)


def test_radius_error_scales_distance():
    # 바퀴 반지름을 3% 크게 잡으면 거리도 3% 크게 나온다
    true_r, wrong_r, angle = 0.033, 0.033 * 1.03, 30.0
    ds_true, _ = wheel_step(angle * true_r, angle * true_r, 0.287)
    ds_wrong, _ = wheel_step(angle * wrong_r, angle * wrong_r, 0.287)
    assert ds_wrong / ds_true == pytest.approx(1.03)


def test_relative_and_error():
    start = (-2.0, -0.5, math.pi / 2)
    moved = (-2.0, 0.5, math.pi / 2)        # 북쪽을 보고 1 m 전진
    rel = relative(start, moved)
    assert rel == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)
    pos, yaw = error((1.0, 0.1, 0.0), rel)
    assert pos == pytest.approx(0.1)
    assert yaw == pytest.approx(0.0)


def test_normalize():
    assert normalize(3 * math.pi) == pytest.approx(math.pi)
    assert normalize(-math.pi / 2) == pytest.approx(-math.pi / 2)


def test_plan_square():
    segs = plan('square', 2, 0.2, 0.5)
    assert len(segs) == 16
    assert sum(v * t for v, _, t in segs) == pytest.approx(8.0)
    assert sum(w * t for _, w, t in segs) == pytest.approx(4 * math.pi)
