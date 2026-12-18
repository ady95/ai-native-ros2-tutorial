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


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))
