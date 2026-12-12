import os
import xml.etree.ElementTree as ET

import pytest

from patrol_mission.mission import load_route, Mission

HERE = os.path.dirname(__file__)
WPS = [{'name': n} for n in 'ABC']


def names(m, results):
    seen = []
    for ok in results:
        t = m.next_target()
        if t is None:
            break
        seen.append(t['name'])
        m.report(ok)
    return seen


def test_two_rounds_all_success():
    m = Mission(WPS, rounds=2)
    assert names(m, [True] * 10) == list('ABCABC')
    assert m.next_target() is None and not m.aborted


def test_single_failure_is_skipped():
    m = Mission(WPS, rounds=1)
    assert names(m, [True, False, True]) == list('ABC')
    assert not m.aborted


def test_consecutive_failures_abort():
    m = Mission(WPS, rounds=3, max_consecutive_failures=2)
    assert names(m, [True, False, False, True]) == list('ABC')
    assert m.aborted and m.next_target() is None


def test_route_files():
    for f in ('patrol.yaml', 'unreachable.yaml'):
        home, wps = load_route(os.path.join(HERE, '..', 'config', f))
        assert {'x', 'y', 'yaw'} <= home.keys()
        assert all('name' in w for w in wps)


def test_missing_home(tmp_path):
    f = tmp_path / 'r.yaml'
    f.write_text('waypoints: []\n')
    with pytest.raises(ValueError, match='home'):
        load_route(str(f))


def test_custom_bt_is_valid_and_shorter():
    root = ET.parse(os.path.join(HERE, '..', 'behavior_trees', 'patrol_nav.xml')).getroot()
    assert root.get('BTCPP_format') == '4'
    top = root.find('BehaviorTree/RecoveryNode')
    assert top.get('number_of_retries') == '2'
    tags = {e.tag for e in root.iter()}
    assert 'Spin' not in tags and 'Wait' not in tags and 'BackUp' in tags
