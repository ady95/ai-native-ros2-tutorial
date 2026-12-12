"""차동 구동(differential drive) 오도메트리 계산. ROS에 의존하지 않아 단위 테스트가 쉽다."""
import math


def wheel_step(d_left, d_right, wheel_separation):
    """두 바퀴의 이동 거리(m)로 로봇 중심의 이동 거리와 회전각을 구한다."""
    ds = (d_right + d_left) / 2.0
    dth = (d_right - d_left) / wheel_separation
    return ds, dth


def integrate(pose, ds, dth):
    """(x, y, yaw)에 한 스텝의 이동(ds, dth)을 더한다. 중간 방향(yaw + dth/2)으로 근사한다."""
    x, y, yaw = pose
    mid = yaw + dth / 2.0
    return (x + ds * math.cos(mid), y + ds * math.sin(mid), normalize(yaw + dth))


def normalize(angle):
    """각도를 -pi..pi로 맞춘다."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def relative(start, pose):
    """pose를 start 자세 기준 좌표로 바꾼다. 출발점이 서로 다른 두 추정을 비교할 때 쓴다."""
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    c, s = math.cos(-start[2]), math.sin(-start[2])
    return (c * dx - s * dy, s * dx + c * dy, normalize(pose[2] - start[2]))


def error(estimate, truth):
    """위치 오차(m)와 방향 오차(도)."""
    pos = math.dist(estimate[:2], truth[:2])
    yaw = math.degrees(abs(normalize(estimate[2] - truth[2])))
    return pos, yaw
