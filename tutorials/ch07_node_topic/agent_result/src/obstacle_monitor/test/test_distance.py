# Copyright 2026 reader
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math

from obstacle_monitor.distance import (
    front_min_distance, is_valid_range, is_warning, normalize_angle)
import pytest

INF = math.inf
NAN = math.nan


def test_normalize_angle_basic():
    assert normalize_angle(0.0) == pytest.approx(0.0)
    assert normalize_angle(2 * math.pi) == pytest.approx(0.0)
    assert normalize_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert normalize_angle(-3 * math.pi / 2) == pytest.approx(math.pi / 2)
    assert normalize_angle(5 * math.pi) == pytest.approx(math.pi, abs=1e-9) or \
        normalize_angle(5 * math.pi) == pytest.approx(-math.pi, abs=1e-9)


def test_normalize_angle_range():
    for k in range(-40, 41):
        a = normalize_angle(k * 0.7)
        assert -math.pi - 1e-12 <= a <= math.pi + 1e-12


def test_is_valid_range():
    assert is_valid_range(1.0, 0.1, 10.0)
    assert is_valid_range(0.1, 0.1, 10.0)
    assert is_valid_range(10.0, 0.1, 10.0)
    assert not is_valid_range(0.05, 0.1, 10.0)
    assert not is_valid_range(10.5, 0.1, 10.0)
    assert not is_valid_range(INF, 0.1, 10.0)
    assert not is_valid_range(NAN, 0.1, 10.0)


def _scan_0_2pi(n=360):
    inc = 2 * math.pi / n
    return 0.0, inc, n


def test_full_scan_0_to_2pi_front_wraps():
    # 1 degree per beam, 0..359 deg; front is +-30 deg => beams 0..30 and 330..359
    angle_min, inc, n = _scan_0_2pi(360)
    ranges = [5.0] * n
    ranges[350] = 0.8   # -10 deg (end of array, in front)
    ranges[5] = 1.2     # +5 deg
    ranges[90] = 0.2    # side, must be ignored
    ranges[180] = 0.1   # rear, must be ignored
    d = front_min_distance(ranges, angle_min, inc, 0.12, 3.5, 60.0)
    assert d == pytest.approx(0.8)


def test_wrapped_end_of_array_only():
    angle_min, inc, n = _scan_0_2pi(360)
    ranges = [5.0] * n
    ranges[359] = 0.4
    assert front_min_distance(
        ranges, angle_min, inc, 0.12, 3.5, 60.0) == pytest.approx(0.4)


def test_wrapped_start_of_array_only():
    angle_min, inc, n = _scan_0_2pi(360)
    ranges = [5.0] * n
    ranges[0] = 0.4
    assert front_min_distance(
        ranges, angle_min, inc, 0.12, 3.5, 60.0) == pytest.approx(0.4)


def test_boundary_inclusive_and_just_outside():
    angle_min, inc, n = _scan_0_2pi(360)
    ranges = [5.0] * n
    ranges[30] = 0.3    # exactly +30 deg: inside
    ranges[330] = 0.35  # exactly -30 deg: inside
    ranges[31] = 0.1    # +31 deg: outside
    ranges[329] = 0.1   # -31 deg: outside
    assert front_min_distance(
        ranges, angle_min, inc, 0.05, 10.0, 60.0) == pytest.approx(0.3)
    ranges[30] = 5.0
    assert front_min_distance(
        ranges, angle_min, inc, 0.05, 10.0, 60.0) == pytest.approx(0.35)
    ranges[330] = 5.0
    assert front_min_distance(
        ranges, angle_min, inc, 0.05, 10.0, 60.0) == pytest.approx(5.0)


def test_symmetric_scan_minus_pi_to_pi():
    n = 361
    inc = 2 * math.pi / 360
    angle_min = -math.pi
    ranges = [4.0] * n
    ranges[180] = 0.6  # 0 rad
    ranges[0] = 0.1    # -pi (rear)
    assert front_min_distance(
        ranges, angle_min, inc, 0.12, 3.5, 60.0) == pytest.approx(0.6)


def test_invalid_values_ignored():
    angle_min, inc, n = _scan_0_2pi(360)
    ranges = [5.0] * n
    ranges[0] = INF
    ranges[1] = NAN
    ranges[2] = 0.05   # below range_min
    ranges[3] = 99.0   # above range_max
    ranges[4] = 2.0
    assert front_min_distance(
        ranges, angle_min, inc, 0.12, 3.5, 60.0) == pytest.approx(2.0)


def test_range_min_max_inclusive():
    ranges = [0.12, 3.5]
    assert front_min_distance(ranges, 0.0, 0.01, 0.12, 3.5, 60.0) == \
        pytest.approx(0.12)


def test_no_valid_value_returns_inf():
    angle_min, inc, n = _scan_0_2pi(360)
    ranges = [INF] * n
    ranges[0] = NAN
    ranges[1] = 0.01
    ranges[2] = 100.0
    ranges[180] = 0.5  # valid but rear
    d = front_min_distance(ranges, angle_min, inc, 0.12, 3.5, 60.0)
    assert math.isinf(d) and d > 0


def test_empty_ranges_returns_inf():
    assert front_min_distance([], 0.0, 0.01, 0.1, 3.0, 60.0) == INF


def test_front_angle_param_changes_sector():
    angle_min, inc, n = _scan_0_2pi(360)
    ranges = [5.0] * n
    ranges[45] = 1.0  # +45 deg
    assert front_min_distance(
        ranges, angle_min, inc, 0.12, 10.0, 60.0) == pytest.approx(5.0)
    assert front_min_distance(
        ranges, angle_min, inc, 0.12, 10.0, 100.0) == pytest.approx(1.0)


def test_is_warning():
    assert is_warning(0.4, 0.5)
    assert not is_warning(0.5, 0.5)
    assert not is_warning(0.6, 0.5)
    assert not is_warning(INF, 0.5)
