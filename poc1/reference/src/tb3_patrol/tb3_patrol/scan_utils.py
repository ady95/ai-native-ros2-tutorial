"""LaserScan 처리 함수 (ROS 없이 단위 테스트할 수 있도록 분리)."""
import math


def normalize_angle(a):
    """각도를 (-pi, pi]로 맞춘다. TurtleBot3 LiDAR는 0~2pi로 나오므로 정면 판정 전에 필요하다."""
    return math.atan2(math.sin(a), math.cos(a))


def min_front_range(ranges, angle_min, angle_increment, range_min, range_max,
                    half_width=math.radians(30.0)):
    """정면(각도 0) ±half_width 안의 가장 가까운 유효 거리. 없으면 inf."""
    best = math.inf
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        if abs(normalize_angle(angle_min + i * angle_increment)) <= half_width + 1e-9:
            best = min(best, r)
    return best
