"""LaserScan 계산. ROS 메시지 대신 숫자만 받아 단위 테스트가 쉽다."""
import math


def beam_angle(angle_min, angle_increment, i):
    """i번째 빔의 각도(rad, -pi..pi)."""
    a = angle_min + i * angle_increment
    return math.atan2(math.sin(a), math.cos(a))


def angle_diff(a, b):
    """두 각도의 차이(rad, -pi..pi). -179도와 179도의 차이는 2도다."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def usable_range(r, range_min, range_max):
    """쓸 수 있는 거리면 그 값, 아니면 None. -inf는 '너무 가까워 못 잼'(REP 117)이므로 range_min으로 본다."""
    if r == -math.inf:
        return range_min
    if not math.isfinite(r) or r < range_min or r > range_max:
        return None
    return r


def sector_min(ranges, angle_min, angle_increment, range_min, range_max,
               center=0.0, width=math.radians(30)):
    """center를 중심으로 width 폭 구간에서 가장 가까운 유효 거리와 그 각도를 돌려준다.

    +inf·nan·측정 범위 밖 값은 버리고, -inf(너무 가까움)는 range_min으로 본다. 유효한 값이 없으면 (None, None).
    """
    best, best_angle = None, None
    for i, r in enumerate(ranges):
        r = usable_range(r, range_min, range_max)
        if r is None:
            continue
        a = beam_angle(angle_min, angle_increment, i)
        if abs(angle_diff(a, center)) > width / 2:
            continue
        if best is None or r < best:
            best, best_angle = r, a
    return best, best_angle


def sector_kth(ranges, angle_min, angle_increment, range_min, range_max,
               center=0.0, width=math.radians(30), k=3):
    """구간 안에서 k번째로 가까운 유효 거리. 유효한 빔이 k개보다 적으면 None.

    이 값이 경계 안이면 빔 k개 이상이 경계 안에 있다는 뜻이다. 빔 k-1개까지의 튀는 값은 무시하지만,
    빔 k개를 채우지 못하는 가는 물체도 놓친다. k=1이면 sector_min과 같다.
    """
    usable = (usable_range(r, range_min, range_max) for r in ranges)
    near = sorted(r for i, r in enumerate(usable)
                  if r is not None
                  and abs(angle_diff(beam_angle(angle_min, angle_increment, i), center)) <= width / 2)
    return near[k - 1] if len(near) >= k else None


def zone(distance, warn, stop):
    """거리로 구역을 정한다. 아무것도 안 보이면 CLEAR."""
    if distance is None or distance > warn:
        return 'CLEAR'
    return 'STOP' if distance <= stop else 'WARN'


def next_zone(prev, distance, warn, stop, margin, hold_blind=True):
    """이전 구역을 감안한 구역 판정(히스테리시스).

    들어갈 때는 warn·stop 그대로, 빠져나올 때는 margin만큼 더 멀어져야 한다.
    STOP에서 유효한 거리가 사라지면(None) 장애물이 치워진 것인지 너무 가까워 안 보이는 것인지 알 수 없으므로
    hold_blind가 참이면 STOP을 유지한다.
    """
    if hold_blind and prev == 'STOP' and distance is None:
        return 'STOP'
    if prev == 'STOP':
        stop += margin
    if prev in ('STOP', 'WARN'):
        warn += margin
    return zone(distance, warn, stop)
