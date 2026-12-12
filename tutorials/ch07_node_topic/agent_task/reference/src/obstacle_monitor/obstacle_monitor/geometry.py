"""스캔에서 전방 최소 거리를 구하는 순수 함수."""
import math


def normalize(angle):
    """각도를 -π~π로 정규화한다."""
    return math.atan2(math.sin(angle), math.cos(angle))


def front_min_distance(ranges, angle_min, angle_increment, range_min, range_max,
                       front_angle_deg):
    """전방 ±front_angle_deg/2 안의 유효한 최소 거리. 없으면 inf."""
    half = math.radians(front_angle_deg) / 2.0
    best = math.inf
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        if abs(normalize(angle_min + i * angle_increment)) <= half + 1e-9:
            best = min(best, r)
    return best
