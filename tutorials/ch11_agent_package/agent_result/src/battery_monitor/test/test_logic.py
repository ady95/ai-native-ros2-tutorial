from battery_monitor.logic import CRITICAL, judge_state, LOW, OK

L, C, H = 11.0, 10.5, 0.2


def j(prev, v):
    return judge_state(prev, v, L, C, H)


def test_initial():
    assert j(None, 12.0) == OK
    assert j(None, 11.0) == OK
    assert j(None, 10.9) == LOW
    assert j(None, 10.5) == LOW
    assert j(None, 10.4) == CRITICAL


def test_worsening():
    assert j(OK, 10.9) == LOW
    assert j(OK, 10.4) == CRITICAL
    assert j(LOW, 10.4) == CRITICAL
    assert j(OK, 11.0) == OK


def test_low_recovery_needs_hysteresis():
    assert j(LOW, 11.1) == LOW
    assert j(LOW, 11.19) == LOW
    assert j(LOW, 11.2) == OK


def test_critical_recovery():
    assert j(CRITICAL, 10.6) == CRITICAL
    assert j(CRITICAL, 10.7) == LOW
    assert j(CRITICAL, 11.1) == LOW
    assert j(CRITICAL, 11.2) == OK
