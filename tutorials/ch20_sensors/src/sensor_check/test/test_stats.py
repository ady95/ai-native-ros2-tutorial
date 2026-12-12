import math

import pytest
from sensor_check.stats import front_index, judge_rate, judge_stat, mean_std, rate_from_stamps


def test_rate_from_stamps():
    assert rate_from_stamps([k * 0.1 for k in range(101)]) == pytest.approx(10.0)
    assert rate_from_stamps([1.0]) == 0.0
    assert rate_from_stamps([2.0, 2.0]) == 0.0


def test_judge_rate_tolerance():
    assert judge_rate(9.6, 10.0, 0.05)['pass']
    assert not judge_rate(9.4, 10.0, 0.05)['pass']


def test_mean_std():
    m, s = mean_std([1.0, 2.0, 3.0])
    assert m == 2.0 and s == pytest.approx(1.0)
    assert mean_std([]) == (None, None)


def test_judge_stat_mean_and_std():
    vals = [1.75 + 0.01 * math.sin(k) for k in range(100)]
    assert judge_stat(vals, 1.75, 0.01, 0.02)['pass']
    assert not judge_stat(vals, 1.75, 0.01, 0.002)['pass']    # 노이즈가 기준보다 큼
    assert not judge_stat(vals, 1.70, 0.01)['pass']           # 평균이 어긋남
    assert not judge_stat([])['pass']                         # 표본 없음은 실패


def test_front_index():
    # -π~π를 360개로 나눈 스캔에서 정면(0 rad)은 가운데
    inc = 2 * math.pi / 360
    assert front_index(-math.pi, inc, 360) == 180
    assert front_index(-0.5, 0.1, 3) == 2     # 범위를 넘으면 끝 인덱스
