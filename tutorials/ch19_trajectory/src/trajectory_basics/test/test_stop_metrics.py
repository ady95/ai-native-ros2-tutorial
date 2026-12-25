from trajectory_basics.stop_metrics import find_switch, lag_seconds, stop_metrics

DT, V = 0.002, -1.0


def ramp_then_hold(n=100, lag=9):
    """등속으로 가다가 n번째 표본에서 실제 위치 유지로 바뀌는 이상적인 기록."""
    s = [(i * DT, V * i * DT, V * (i - lag) * DT, V) for i in range(n)]
    stop = s[-1][2]
    return s + [((n + i) * DT, stop, stop, 0.0) for i in range(50)]


def test_lag():
    assert abs(lag_seconds(ramp_then_hold()[:100], V) - 0.018) < 1e-9


def test_switch_found_and_single_outlier_ignored():
    s = ramp_then_hold()
    t, r, p, v = s[40]
    s[40] = (t, r + 0.01, p, v)
    assert find_switch(s, V) == 100
    assert find_switch(ramp_then_hold()[:100], V) is None


def test_instant_stop():
    m = stop_metrics(ramp_then_hold(), 100)
    assert m['travel'] == 0.0 and m['stop_time'] == 0.0
    assert abs(m['peak_decel'] - 1.0 / DT) < 1e-6
