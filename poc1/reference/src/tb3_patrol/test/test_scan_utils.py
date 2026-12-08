import math

from tb3_patrol.scan_utils import min_front_range, normalize_angle


def scan(values, angle_min=0.0):
    inc = 2 * math.pi / len(values)
    return values, angle_min, inc, 0.12, 3.5


def test_normalize():
    assert math.isclose(normalize_angle(2 * math.pi - 0.1), -0.1, abs_tol=1e-9)


def test_front_includes_wraparound():
    # 0~2pi 스캔에서 350도(= -10도) 방향의 장애물도 정면이다
    v = [math.inf] * 360
    v[350] = 0.8
    v[90] = 0.3   # 옆쪽은 무시
    assert math.isclose(min_front_range(*scan(v)), 0.8)


def test_invalid_values_ignored():
    v = [math.inf] * 360
    v[0] = 0.05   # range_min 미만
    v[5] = float('nan')
    v[10] = 1.2
    assert math.isclose(min_front_range(*scan(v)), 1.2)


def test_no_valid_returns_inf():
    assert min_front_range(*scan([math.inf] * 360)) == math.inf
