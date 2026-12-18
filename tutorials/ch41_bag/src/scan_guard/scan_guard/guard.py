"""LiDAR 거리값 정리 규칙. ROS 없이 시험할 수 있게 노드 밖에 둔다."""
import math


def clean_ranges(ranges, range_min, max_range):
    """믿을 수 없는 값을 inf(측정 없음)로 바꾼다.

    - NaN, range_min 미만(센서 바로 앞 잡음), max_range 초과(신뢰 거리 밖)
    - 나머지 값은 그대로 둔다
    """
    out = []
    for r in ranges:
        if math.isnan(r) or r < range_min or r > max_range:
            out.append(math.inf)
        else:
            out.append(r)
    return out
