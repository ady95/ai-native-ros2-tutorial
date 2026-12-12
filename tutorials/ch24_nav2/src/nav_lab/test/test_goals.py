import math

import pytest

from nav_lab.goals import load_goals, yaw_to_quat


def test_load_defaults(tmp_path):
    f = tmp_path / 'g.yaml'
    f.write_text('initial: {x: 1, y: 2}\ngoals:\n  - {x: 0.5, y: 1.0}\n  - {name: b, x: 1, y: 1, yaw: 90}\n')
    initial, goals = load_goals(str(f))
    assert initial == {'x': 1, 'y': 2}
    assert goals[0] == {'name': 'goal0', 'x': 0.5, 'y': 1.0, 'yaw': 0.0}
    assert goals[1]['yaw'] == 90


def test_missing_coordinate(tmp_path):
    f = tmp_path / 'g.yaml'
    f.write_text('goals:\n  - {x: 1}\n')
    with pytest.raises(ValueError, match='y'):
        load_goals(str(f))


def test_yaw_to_quat():
    z, w = yaw_to_quat(90)
    assert (z, w) == pytest.approx((math.sqrt(0.5), math.sqrt(0.5)))
    assert yaw_to_quat(0) == pytest.approx((0.0, 1.0))


def test_package_goals_file():
    import os
    here = os.path.dirname(__file__)
    initial, goals = load_goals(os.path.join(here, '..', 'config', 'goals.yaml'))
    assert initial['x'] == goals[-1]['x']      # 마지막 목표는 출발점으로 돌아온다
    assert any(g['name'] == 'outside' for g in goals)
