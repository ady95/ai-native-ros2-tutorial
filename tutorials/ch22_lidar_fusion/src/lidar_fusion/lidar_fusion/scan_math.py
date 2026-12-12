"""LaserScan 계산. ROS 메시지 대신 숫자만 받아 단위 테스트가 쉽다."""
import math


def beam_angle(angle_min, angle_increment, i):
    """i번째 빔의 각도(rad, -pi..pi)."""
    a = angle_min + i * angle_increment
    return math.atan2(math.sin(a), math.cos(a))


def angle_diff(a, b):
    """두 각도의 차이(rad, -pi..pi). -179도와 179도의 차이는 2도다."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def sector_min(ranges, angle_min, angle_increment, range_min, range_max,
               center=0.0, width=math.radians(30)):
    """center를 중심으로 width 폭 구간에서 가장 가까운 유효 거리와 그 각도를 돌려준다.

    inf·nan·측정 범위 밖 값은 버린다. 유효한 값이 없으면 (None, None).
    """
    best, best_angle = None, None
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = beam_angle(angle_min, angle_increment, i)
        if abs(angle_diff(a, center)) > width / 2:
            continue
        if best is None or r < best:
            best, best_angle = r, a
    return best, best_angle


def zone(distance, warn, stop):
    """거리로 구역을 정한다. 아무것도 안 보이면 CLEAR."""
    if distance is None or distance > warn:
        return 'CLEAR'
    return 'STOP' if distance <= stop else 'WARN'
