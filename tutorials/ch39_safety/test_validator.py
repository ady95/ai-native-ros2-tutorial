"""39-2: 검증기 단위 시험 (ROS 없이 pytest)."""
from kinematics import tool_position
from validator import check_plan

PICK = [0.0, -1.2, 1.5, -1.87, -1.57, 0.0]
HOME = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]


def step(tool, **args):
    return {'tool': tool, 'args': args}


def test_fk_home():
    x, y, z = tool_position(HOME)
    assert abs(x) < 0.01 and abs(y - 0.233) < 0.001 and abs(z - 1.079) < 0.001


def test_normal_plan_passes():
    plan = {'steps': [step('move_to_pose', name='pick_above', duration_s=4),
                      step('move_to_pose', name='place_above', duration_s=4)]}
    assert check_plan(plan, HOME)[1] == []


def test_table_inside_joint_range():
    # 37장 검사(관절 범위 -2.5 ~ -0.5)는 통과하지만 공구 끝이 작업대 아래로 간다
    plan = {'steps': [step('move_joint', joint='shoulder_lift_joint', position_rad=-0.5,
                           duration_s=3)]}
    problem = check_plan(plan, PICK)[1][0]
    assert 'table' in problem['message'] and not problem['fixable']


def test_keep_out_on_the_way():
    # 끝 자세는 상자 밖이지만 가는 길에 부품 상자를 지난다
    plan = {'steps': [step('move_joint', joint='shoulder_pan_joint', position_rad=-2.0,
                           duration_s=6)]}
    problem = check_plan(plan, PICK)[1][0]
    assert 'parts_bin' in problem['message'] and problem['fixable']


def test_tcp_speed_needs_longer_duration():
    plan = {'steps': [step('move_joint', joint='shoulder_pan_joint', position_rad=2.0,
                           duration_s=2.0)]}
    assert 'tool speed' in check_plan(plan, PICK)[1][0]['message']


def test_second_step_starts_from_first_end():
    plan = {'steps': [step('move_to_pose', name='pick_above', duration_s=4),
                      step('move_joint_by', joint='elbow_joint', delta_rad=1.0, duration_s=3)]}
    assert check_plan(plan, HOME)[1][0]['message'].startswith('step 2')


def test_not_a_motion_tool():
    plan = {'steps': [step('open_gripper')]}
    assert 'tool must be one of' in check_plan(plan, HOME)[1][0]['message']
