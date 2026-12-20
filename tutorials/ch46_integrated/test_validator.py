"""46장 검증기 단위 시험 (ROS 불필요): python3 -m pytest -q test_validator.py"""
from validator import check_plan

STATE = {'boxes_on_table': [{'color': c, 'x': 0.5, 'y': -0.2} for c in ('red', 'green', 'blue')],
         'mobile_robot': {'at': 'dock', 'tray': {'0': None, '1': None}}}


def check(steps):
    return check_plan({'reply': '', 'steps': steps}, STATE)


def test_normal_delivery_passes():
    assert check([{'skill': 'load', 'color': 'red', 'slot': 0},
                  {'skill': 'load', 'color': 'blue', 'slot': 1},
                  {'skill': 'drive', 'to': 'B'}]) == []


def test_empty_plan_passes():
    assert check([]) == []


def test_zone_c_is_not_fixable():
    p = check([{'skill': 'load', 'color': 'green', 'slot': 0}, {'skill': 'drive', 'to': 'C'}])
    assert p and not p[0]['fixable'] and 'zone C' in p[0]['message']


def test_missing_box_is_not_fixable():
    p = check([{'skill': 'load', 'color': 'yellow', 'slot': 0}])
    assert p and not p[0]['fixable']


def test_load_away_from_dock_is_fixable():
    p = check([{'skill': 'drive', 'to': 'A'}, {'skill': 'load', 'color': 'red', 'slot': 0}])
    assert p and p[0]['fixable'] and 'dock' in p[0]['message']


def test_third_box_does_not_fit():
    p = check([{'skill': 'load', 'color': 'red', 'slot': 0},
               {'skill': 'load', 'color': 'green', 'slot': 1},
               {'skill': 'load', 'color': 'blue', 'slot': 1}])
    assert p and p[0]['fixable'] and 'already holds' in p[0]['message']


def test_same_box_twice_is_rejected():
    p = check([{'skill': 'load', 'color': 'red', 'slot': 0},
               {'skill': 'load', 'color': 'red', 'slot': 1}])
    assert p and 'no red box' in p[0]['message']


def test_bad_format_is_fixable():
    assert check_plan({'_raw': 'sure!'}, STATE)[0]['fixable']
    assert check([{'skill': 'fly', 'to': 'A'}])[0]['fixable']
    assert check([{'skill': 'load', 'color': 'red', 'slot': True}])[0]['fixable']
