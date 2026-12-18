from logistics_mission.classifier import normalize, vote
from logistics_mission.zones import item_bearing, zone_for


def test_zone_mapping():
    assert [zone_for(k) for k in ('suitcase', 'backpack', 'teddy_bear', 'other')] == list('ABCR')
    assert zone_for('whatever') == 'R'


def test_normalize_and_vote():
    assert normalize('Teddy Bear') == 'teddy_bear'
    assert normalize('chair') == 'other'
    assert vote(['other', 'backpack', 'backpack']) == 'backpack'
    assert vote([]) is None


def test_views_and_vote_tiebreak():
    import cv2
    import numpy as np
    from logistics_mission.classifier import views
    ok, buf = cv2.imencode('.png', np.zeros((48, 64, 3), np.uint8))
    assert len(views(buf.tobytes())) == 3
    assert vote(['backpack', 'suitcase', 'other']) == 'backpack'
    assert normalize('Luggage') == 'suitcase' and normalize('rucksack') == 'backpack'


def test_item_bearing():
    import math
    assert abs(item_bearing(-2.0, -0.5, 0.0)) < 1e-9
    assert abs(item_bearing(-2.0, -0.5, math.radians(15)) + math.radians(15)) < 1e-9
    assert item_bearing(-2.0, -0.6, 0.0) > 0
