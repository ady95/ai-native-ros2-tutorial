import math

from scan_guard.bag_report import find_gaps
from scan_guard.guard import clean_ranges


def test_clean_ranges_keeps_valid_values():
    assert clean_ranges([0.5, 1.0, 3.4], 0.12, 3.5) == [0.5, 1.0, 3.4]


def test_clean_ranges_marks_invalid_as_inf():
    out = clean_ranges([math.nan, 0.05, 3.6], 0.12, 3.5)
    assert all(math.isinf(r) for r in out)


def test_find_gaps_reports_long_silence():
    times = [i * 0.2 for i in range(50)] + [12.0 + i * 0.2 for i in range(50)]
    assert find_gaps(times, 0.0) == [(9.8, 2.2)]


def test_find_gaps_ignores_regular_stream():
    assert find_gaps([i * 0.2 for i in range(100)], 0.0) == []
