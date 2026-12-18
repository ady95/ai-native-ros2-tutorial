"""장소 정의와 종류→구역 대응 (ROS 비의존)."""
import math

# 이름: (x, y, 방향[도])
PLACES = {
    'P': (-2.0, -0.5, 0.0),
    'A': (1.8, -0.45, 0.0),
    'B': (0.5, 1.7, 90.0),
    'C': (-1.0, 1.6, 180.0),
    'R': (0.5, -1.7, -90.0),
}

ITEM_SPOT = (-1.3, -0.5)   # 집하 지점의 물품 위치(요구사항에 고정값으로 주어짐)

KIND_TO_ZONE = {
    'suitcase': 'A',
    'backpack': 'B',
    'teddy_bear': 'C',
    'other': 'R',
}


def zone_for(kind):
    return KIND_TO_ZONE.get(kind, 'R')


def yaw_rad(name):
    return math.radians(PLACES[name][2])


def item_bearing(x, y, yaw):
    """로봇 자세 (x, y, yaw[rad])에서 본 물품 방향 오차[rad]. 0이면 정면, 양수면 왼쪽."""
    return angle_diff(math.atan2(ITEM_SPOT[1] - y, ITEM_SPOT[0] - x), yaw)


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))
