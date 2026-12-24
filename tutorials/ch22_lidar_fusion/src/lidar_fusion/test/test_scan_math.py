import math

import pytest

from lidar_fusion.scan_math import (angle_diff, beam_angle, next_zone, sector_kth, sector_min,
                                    zone)

# TurtleBot3 LDS와 같은 360빔, 0..2pi 스캔
N, INC = 360, 2 * math.pi / 360


def scan_with(hits, default=math.inf):
    r = [default] * N
    for deg, dist in hits.items():
        r[deg % N] = dist
    return r


def test_front_sector_picks_nearest():
    r = scan_with({0: 1.2, 10: 0.9, 20: 0.5})   # 20도는 30도 폭(±15도) 밖
    d, a = sector_min(r, 0.0, INC, 0.12, 3.5)
    assert d == pytest.approx(0.9)
    assert math.degrees(a) == pytest.approx(10.0)


def test_wraps_around_zero():
    # 0..2pi 스캔에서 정면 구간은 345~359도와 0~15도로 나뉜다
    r = scan_with({350: 0.7, 5: 0.8})
    d, a = sector_min(r, 0.0, INC, 0.12, 3.5)
    assert d == pytest.approx(0.7)
    assert math.degrees(a) == pytest.approx(-10.0)


def test_rear_sector():
    r = scan_with({180: 0.4, 0: 0.2})
    d, _ = sector_min(r, 0.0, INC, 0.12, 3.5, center=math.pi)
    assert d == pytest.approx(0.4)


def test_invalid_values_ignored():
    r = scan_with({0: 0.0, 1: float('nan'), 2: 5.0, 3: 0.05, 4: 1.0})
    d, _ = sector_min(r, 0.0, INC, 0.12, 3.5)
    assert d == pytest.approx(1.0)


def test_nothing_visible():
    assert sector_min(scan_with({}), 0.0, INC, 0.12, 3.5) == (None, None)


def test_zone():
    assert zone(None, 0.5, 0.3) == 'CLEAR'
    assert zone(0.6, 0.5, 0.3) == 'CLEAR'
    assert zone(0.5, 0.5, 0.3) == 'WARN'
    assert zone(0.3, 0.5, 0.3) == 'STOP'


def test_angles():
    assert math.degrees(beam_angle(0.0, INC, 359)) == pytest.approx(-1.0)
    assert math.degrees(angle_diff(math.radians(179), math.radians(-179))) == pytest.approx(-2.0)


def test_sector_kth_ignores_outliers():
    r = scan_with({0: 0.2, 1: 0.9, 2: 1.0, 3: 1.1, 180: 0.1})
    assert sector_kth(r, 0.0, INC, 0.12, 3.5, k=1) == pytest.approx(0.2)
    assert sector_kth(r, 0.0, INC, 0.12, 3.5, k=3) == pytest.approx(1.0)
    assert sector_kth(r, 0.0, INC, 0.12, 3.5, k=5) is None      # 구간 안의 유효한 빔은 4개


def test_next_zone_hysteresis():
    def step(prev, d):
        return next_zone(prev, d, 0.5, 0.3, 0.05)
    assert step(None, 0.32) == 'WARN'
    assert step('WARN', 0.30) == 'STOP'
    assert step('STOP', 0.32) == 'STOP'       # 경계를 조금 넘어도 유지
    assert step('STOP', 0.36) == 'WARN'
    assert step('WARN', 0.52) == 'WARN'
    assert step('WARN', 0.56) == 'CLEAR'
    assert step('STOP', 1.0) == 'CLEAR'


def test_too_close_and_blind():
    r = scan_with({0: -math.inf, 1: 0.5})                 # -inf: 너무 가까워 못 잼(REP 117)
    assert sector_min(r, 0.0, INC, 0.12, 3.5)[0] == pytest.approx(0.12)
    assert sector_kth(r, 0.0, INC, 0.12, 3.5, k=1) == pytest.approx(0.12)
    assert next_zone('STOP', None, 0.5, 0.3, 0.05) == 'STOP'
    assert next_zone('STOP', None, 0.5, 0.3, 0.05, hold_blind=False) == 'CLEAR'
    assert next_zone('WARN', None, 0.5, 0.3, 0.05) == 'CLEAR'
    assert next_zone(None, None, 0.5, 0.3, 0.05) == 'CLEAR'
