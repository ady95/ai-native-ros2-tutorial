import math

from obstacle_monitor.geometry import front_min_distance, normalize

INC = 2 * math.pi / 360


def scan(values):
    ranges = [2.0] * 360
    for i, r in values.items():
        ranges[i] = r
    return ranges


def test_normalize():
    assert math.isclose(normalize(2 * math.pi - 0.1), -0.1)
    assert math.isclose(normalize(-math.pi / 2), -math.pi / 2)


def test_wraparound_front():
    assert front_min_distance(scan({350: 0.3}), 0.0, INC, 0.12, 3.5, 60.0) == 0.3


def test_side_ignored():
    assert front_min_distance(scan({90: 0.3}), 0.0, INC, 0.12, 3.5, 60.0) == 2.0


def test_invalid_ignored():
    r = scan({0: math.inf, 1: math.nan, 2: 0.05, 3: 9.0, 4: 1.0})
    assert front_min_distance(r, 0.0, INC, 0.12, 3.5, 60.0) == 1.0


def test_no_valid():
    assert math.isinf(front_min_distance([math.inf] * 360, 0.0, INC, 0.12, 3.5, 60.0))
