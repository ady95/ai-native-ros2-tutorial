import math

from kinematics_basics.diff_drive import arc_pose, body_to_wheels, WheelOdometry, wheels_to_body
import pytest


def test_wheel_body_round_trip():
    w_l, w_r = body_to_wheels(0.2, 0.4, 0.05, 0.35)
    assert (w_l, w_r) == pytest.approx((2.6, 5.4))
    assert wheels_to_body(w_l, w_r, 0.05, 0.35) == pytest.approx((0.2, 0.4))


def test_odometry_straight_line():
    odo = WheelOdometry(0.05, 0.35)
    for k in range(101):
        odo.update(k * 0.2, k * 0.2)          # 두 바퀴 모두 20 rad → 1 m
    assert odo.pose() == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)


def test_odometry_follows_arc():
    v, w, t, n = 0.2, 0.4, 6.0, 600
    w_l, w_r = body_to_wheels(v, w, 0.05, 0.35)
    odo = WheelOdometry(0.05, 0.35)
    for k in range(n + 1):
        odo.update(w_l * t * k / n, w_r * t * k / n)
    assert odo.pose() == pytest.approx(arc_pose(v, w, t), abs=1e-6)


def test_spin_in_place():
    odo = WheelOdometry(0.05, 0.35)
    odo.update(0.0, 0.0)
    quarter = math.pi / 2 * 0.35 / 2 / 0.05   # 90° 제자리 회전에 필요한 바퀴 회전각
    for k in range(1, 11):
        odo.update(-quarter * k / 10, quarter * k / 10)
    x, y, th = odo.pose()
    assert (x, y) == pytest.approx((0, 0), abs=1e-12)
    assert th == pytest.approx(math.pi / 2)
