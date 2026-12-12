"""gz_observer의 파싱·판정 테스트(Gazebo 없이). 실행 방법은 python3 -m pytest test_gz_observer.py."""
from gz_observer import judge, parse_pose

SAMPLE = """header {
  stamp { sec: 12 }
}
pose {
  name: "ur"
  id: 9
}
pose {
  name: "pick_box"
  id: 31
  position {
    x: 0.4502
    y: 0.2497
    z: 0.0249
  }
  orientation {
    z: 0.01
    w: 0.9999
  }
}
"""


def test_parse_finds_model():
    pos, quat = parse_pose(SAMPLE, 'pick_box')
    assert pos == [0.4502, 0.2497, 0.0249]
    assert quat == [0.0, 0.0, 0.01, 0.9999]


def test_parse_missing_model():
    assert parse_pose(SAMPLE, 'nothing') == (None, None)


def test_parse_omitted_zero_fields():
    pos, quat = parse_pose(SAMPLE, 'ur')
    assert pos == [0.0, 0.0, 0.0] and quat == [0.0, 0.0, 0.0, 1.0]


def test_judge():
    ok = judge([0.452, 0.249, 0.025], [0, 0, 0, 1], (0.45, 0.25))
    assert ok['success'] and ok['err_xy_m'] < 0.003
    far = judge([0.45, 0.28, 0.025], [0, 0, 0, 1], (0.45, 0.25))
    assert not far['success']
    unmoved = judge([0.45, -0.25, 0.025], [0, 0, 0, 1], (0.45, 0.25))
    assert not unmoved['success'] and unmoved['err_xy_m'] == 0.5
