import math

import pytest

from tf_practice.geometry import orbit_pose, quaternion_to_yaw, yaw_to_quaternion


@pytest.mark.parametrize('yaw', [0.0, 0.5, math.pi / 2, -2.0, 3.0])
def test_yaw_roundtrip(yaw):
    assert quaternion_to_yaw(*yaw_to_quaternion(yaw)) == pytest.approx(yaw)


def test_quaternion_is_unit():
    q = yaw_to_quaternion(1.234)
    assert sum(c * c for c in q) == pytest.approx(1.0)


def test_orbit_quarter_turn():
    x, y, yaw = orbit_pose(t=math.pi, radius=2.0, omega=0.5)  # 0.5 rad/s × π s = 90°
    assert (x, y) == pytest.approx((0.0, 2.0), abs=1e-9)
    assert yaw == pytest.approx(math.pi)
