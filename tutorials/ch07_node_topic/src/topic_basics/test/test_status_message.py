"""사용자 정의 메시지의 상수와 필드 타입을 확인한다."""
from tutorial_interfaces.msg import RobotStatus


def test_constants():
    assert (RobotStatus.MODE_IDLE, RobotStatus.MODE_MOVING, RobotStatus.MODE_ERROR) == (0, 1, 2)


def test_defaults_and_types():
    msg = RobotStatus()
    assert msg.robot_name == ''
    assert msg.mode == 0
    msg.joint_temperatures = [30.0, 31.5]
    assert len(msg.joint_temperatures) == 2
