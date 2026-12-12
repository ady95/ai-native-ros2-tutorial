"""move_group 없이 확인할 수 있는 도우미 함수 테스트."""
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from moveit_basics.client import (duration_s, error_name, joint_constraints,
                                  joint_path_length, JOINTS, pose_constraints, READY,
                                  shifted)
from moveit_msgs.msg import MoveItErrorCodes
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def test_error_names():
    assert error_name(MoveItErrorCodes.SUCCESS) == 'SUCCESS'
    assert error_name(-31) == 'NO_IK_SOLUTION'
    assert error_name(-10) == 'START_STATE_IN_COLLISION'
    assert error_name(-2) == 'INVALID_MOTION_PLAN'
    assert error_name(12345) == 'UNKNOWN(12345)'


def test_joint_constraints():
    c = joint_constraints(READY)
    assert [j.joint_name for j in c.joint_constraints] == JOINTS
    assert c.joint_constraints[1].position == READY[1]
    assert c.joint_constraints[0].tolerance_above == 0.001


def test_pose_constraints():
    p = Pose()
    p.position.x, p.orientation.w = 0.4, 1.0
    c = pose_constraints(p, pos_tol=0.01)
    pc = c.position_constraints[0]
    assert pc.link_name == 'tool0' and pc.header.frame_id == 'base_link'
    assert pc.constraint_region.primitives[0].dimensions[0] == 0.01
    assert c.orientation_constraints[0].orientation.w == 1.0


def test_shifted_keeps_orientation():
    p = Pose()
    p.position.y, p.orientation.z = 0.1, 0.7
    q = shifted(p, dy=-0.2, dz=0.05)
    assert abs(q.position.y + 0.1) < 1e-9 and q.position.z == 0.05
    assert q.orientation.z == 0.7 and p.position.y == 0.1


def test_duration():
    t = JointTrajectory()
    assert duration_s(t) is None
    t.points.append(JointTrajectoryPoint(time_from_start=Duration(sec=1, nanosec=330000000)))
    assert duration_s(t) == 1.33


def test_joint_path_length():
    t = JointTrajectory()
    for q in ([0.0, 0.0], [0.3, 0.4], [0.3, 1.4]):
        t.points.append(JointTrajectoryPoint(positions=q))
    assert joint_path_length(t) == 1.5
