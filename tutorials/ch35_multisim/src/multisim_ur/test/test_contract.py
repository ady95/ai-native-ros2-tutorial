"""contract.py의 순수 함수 시험 (ROS 그래프 없이 돈다)."""
from multisim_ur.contract import HOME, joint_error, JOINTS, make_trajectory, PICK_PLACE, rate_hz


def test_make_trajectory_times():
    traj = make_trajectory(PICK_PLACE, seg_time=1.5)
    assert traj.joint_names == JOINTS
    assert len(traj.points) == len(PICK_PLACE)
    last = traj.points[-1].time_from_start
    assert last.sec + last.nanosec * 1e-9 == 1.5 * len(PICK_PLACE)


def test_joint_error_order_free():
    names = list(reversed(JOINTS))
    pos = list(reversed([q + 0.01 for q in HOME]))
    assert abs(joint_error(names, pos, HOME) - 0.01) < 1e-9


def test_joint_error_missing_joint():
    assert joint_error(JOINTS[:5], HOME[:5], HOME) is None


def test_rate_hz():
    assert rate_hz([0.0, 0.1, 0.2, 0.3]) == 10.0
    assert rate_hz([1.0]) == 0.0
