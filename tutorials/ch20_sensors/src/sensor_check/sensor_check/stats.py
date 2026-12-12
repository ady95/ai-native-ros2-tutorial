"""센서 점검 판정 함수 (ROS 의존 없음)."""
import math


def rate_from_stamps(stamps):
    """메시지 시각(header.stamp, s) 목록 → 평균 주기(Hz). 2개 미만이면 0."""
    if len(stamps) < 2 or stamps[-1] <= stamps[0]:
        return 0.0
    return (len(stamps) - 1) / (stamps[-1] - stamps[0])


def mean_std(values):
    if not values:
        return None, None
    m = sum(values) / len(values)
    var = sum((v - m) ** 2 for v in values) / (len(values) - 1) if len(values) > 1 else 0.0
    return m, math.sqrt(var)


def judge_rate(measured, expected, tolerance):
    """tolerance는 비율(0.1 = ±10%)."""
    ok = abs(measured - expected) <= expected * tolerance
    return {'measured': round(measured, 3), 'expected': expected, 'pass': ok}


def judge_stat(values, mean=None, tolerance=None, max_std=None):
    m, s = mean_std(values)
    out = {'samples': len(values)}
    if m is None:
        out['pass'] = False
        return out
    out['mean'] = round(m, 4)
    out['std'] = round(s, 4)
    ok = True
    if mean is not None:
        ok = ok and abs(m - mean) <= tolerance
        out['expected_mean'] = mean
    if max_std is not None:
        ok = ok and s <= max_std
        out['max_std'] = max_std
    out['pass'] = ok
    return out


def front_index(angle_min, angle_increment, count):
    """LaserScan에서 각도 0(정면)에 가장 가까운 인덱스."""
    i = round(-angle_min / angle_increment)
    return max(0, min(count - 1, i))
