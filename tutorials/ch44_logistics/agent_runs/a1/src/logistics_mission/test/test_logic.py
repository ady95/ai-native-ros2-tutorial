from logistics_mission.classifier import decide, normalize, vote
from logistics_mission.zones import zone_for


def test_zone_mapping():
    assert [zone_for(k) for k in ('suitcase', 'backpack', 'teddy_bear', 'other')] == list('ABCR')
    assert zone_for('whatever') == 'R'


def test_normalize_and_vote():
    assert normalize('Teddy Bear') == 'teddy_bear'
    assert normalize('chair') == 'other'
    assert vote(['other', 'backpack', 'backpack']) == 'backpack'
    assert vote([]) is None


def test_decide():
    base = {'has_visible_wheels': False, 'has_zippered_pockets_or_straps': False,
            'has_fur_like_plush_body': False, 'is_cardboard_box': False, 'hard_shell': False}
    assert decide({**base, 'has_visible_wheels': True, 'hard_shell': True, 'item': 'suitcase'}) == 'suitcase'
    assert decide({**base, 'has_zippered_pockets_or_straps': True, 'item': 'suitcase'}) == 'backpack'
    assert decide({**base, 'has_fur_like_plush_body': True, 'item': 'teddy bear'}) == 'teddy_bear'
    assert decide({**base, 'is_cardboard_box': True, 'item': 'box'}) == 'other'
    assert decide({**base, 'item': 'chair'}) == 'other'
