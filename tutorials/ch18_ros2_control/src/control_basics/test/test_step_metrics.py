from control_basics.step_metrics import step_metrics
import pytest


def ramp_samples():
    """1 s에 계단 명령, 0.1 s 지연 뒤 0.2 s 동안 선형으로 0.3까지, 4 s에 끊고 0.5 s 뒤 정지."""
    s = []
    for k in range(0, 600):
        t = k * 0.01
        if t < 1.1:
            v = 0.0
        elif t < 1.3:
            v = 0.3 * (t - 1.1) / 0.2
        elif t < 4.5:
            v = 0.3
        else:
            v = 0.0
        s.append((t, v))
    return s


def test_step_metrics():
    m = step_metrics(ramp_samples(), 1.0, 4.0, 0.3)
    assert m['dead_time_s'] == pytest.approx(0.11, abs=0.011)
    assert m['rise_to_90pct_s'] == pytest.approx(0.28, abs=0.011)
    assert m['steady_value'] == pytest.approx(0.3)
    assert m['stop_after_release_s'] == pytest.approx(0.5, abs=0.011)


def test_never_moves():
    m = step_metrics([(t * 0.1, 0.0) for t in range(60)], 1.0, 4.0, 0.3)
    assert m['dead_time_s'] is None and m['rise_to_90pct_s'] is None
    assert m['stop_after_release_s'] == 0.0
