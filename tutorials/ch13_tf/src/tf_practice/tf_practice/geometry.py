"""ROS에 의존하지 않는 계산 함수. 단위 테스트 대상."""
import math


def yaw_to_quaternion(yaw):
    """z축 회전각(rad)을 쿼터니언 (x, y, z, w)로 바꾼다."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quaternion_to_yaw(x, y, z, w):
    """쿼터니언에서 z축 회전각(rad)을 꺼낸다."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def orbit_pose(t, radius, omega):
    """원점 둘레를 도는 점의 위치와 진행 방향. 반환: (x, y, yaw)."""
    angle = omega * t
    return (radius * math.cos(angle), radius * math.sin(angle), angle + math.pi / 2.0)
