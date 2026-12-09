import math

import pytest

from ur_pick_place.geometry import BOX, CUP_LEN, parse_xy, tilt_deg, tool0_z_for_tip


def test_tool0_above_tip():
    assert tool0_z_for_tip(BOX) == pytest.approx(BOX + CUP_LEN)


def test_tilt_upright_and_on_side():
    assert tilt_deg(0, 0, 0, 1) == pytest.approx(0.0, abs=1e-4)
    s = math.sin(math.pi / 4)
    assert tilt_deg(s, 0, 0, s) == pytest.approx(0.0, abs=1e-4)        # 옆면으로 누움 = 바로 놓임
    a = math.radians(20) / 2
    assert tilt_deg(math.sin(a), 0, 0, math.cos(a)) == pytest.approx(20.0, abs=1e-4)


def test_parse_xy():
    assert parse_xy([0.4, -0.2], 'box_xy') == (0.4, -0.2)
    with pytest.raises(ValueError):
        parse_xy([0.4], 'box_xy')
