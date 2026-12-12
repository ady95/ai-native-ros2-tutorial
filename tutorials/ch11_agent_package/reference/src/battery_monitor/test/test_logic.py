from battery_monitor.logic import MovingAverage, next_state
import pytest

L, C, H = 11.0, 10.5, 0.2


@pytest.mark.parametrize('state, v, expected', [
    (None, 12.0, 'OK'), (None, 10.8, 'LOW'), (None, 10.0, 'CRITICAL'),
    ('OK', 10.9, 'LOW'), ('OK', 10.4, 'CRITICAL'), ('LOW', 10.4, 'CRITICAL'),
    ('LOW', 11.1, 'LOW'), ('LOW', 11.3, 'OK'),
    ('CRITICAL', 10.6, 'CRITICAL'), ('CRITICAL', 10.8, 'LOW'), ('CRITICAL', 11.3, 'OK'),
])
def test_next_state(state, v, expected):
    assert next_state(state, v, L, C, H) == expected


def test_moving_average():
    m = MovingAverage(3)
    assert [m.add(x) for x in (3, 6, 9, 12)] == [3, 4.5, 6, 9]
    m.resize(2)
    assert m.add(0) == 6
    m.clear()
    assert m.add(1) == 1
