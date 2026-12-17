"""37장: 도구 인자 검사기 단위 시험 (ROS 없이 pytest로 돈다)."""
from tool_schema import POSES, TOOLS, validate

HOME = dict(zip(['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'], POSES['home']))


def test_schema_shape():
    for t in TOOLS:
        assert t['type'] == 'function'
        assert t['function']['parameters']['type'] == 'object'


def test_ok_move():
    ok, out = validate('move_joint', {'joint': 'shoulder_pan_joint', 'position_rad': '0.5',
                                      'duration_s': 2}, HOME)
    assert ok and out['position_rad'] == 0.5


def test_unknown_tool_and_missing_arg():
    assert not validate('rm_rf', {})[0]
    ok, msg = validate('move_joint', {'joint': 'elbow_joint'})
    assert not ok and 'missing' in msg


def test_enum_and_range():
    assert not validate('move_joint', {'joint': 'elbow', 'position_rad': 0,
                                       'duration_s': 2})[0]
    ok, msg = validate('move_joint', {'joint': 'elbow_joint', 'position_rad': 5,
                                      'duration_s': 5}, HOME)
    assert not ok and 'safe range' in msg
    assert not validate('move_to_pose', {'name': 'home', 'duration_s': 30})[0]


def test_speed_limit():
    ok, msg = validate('move_joint', {'joint': 'shoulder_pan_joint', 'position_rad': 2.5,
                                      'duration_s': 1}, HOME)
    assert not ok and 'at least 2.5' in msg
    assert validate('move_to_pose', {'name': 'place_above', 'duration_s': 2}, HOME)[0]


def test_relative_move():
    ok, out = validate('move_joint_by', {'joint': 'wrist_3_joint', 'delta_rad': 0.3,
                                         'duration_s': 1}, HOME)
    assert ok and abs(out['position_rad'] - 0.3) < 1e-9
    assert not validate('move_joint_by', {'joint': 'elbow_joint', 'delta_rad': 3,
                                          'duration_s': 5}, HOME)[0]
