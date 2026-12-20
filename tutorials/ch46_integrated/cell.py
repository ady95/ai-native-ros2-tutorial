"""46장 작업장(cell) 배치 상수. 월드·지도·검증기·안전 감시·평가가 모두 이 값을 쓴다.

좌표는 Gazebo 월드 좌표(m)이며, 지도 원점과 UR5e base_link도 월드 원점에 맞췄다.
"""
import math

WORLD = 'cell46'
ROOM = {'x': (-1.0, 4.0), 'y': (-1.2, 2.8)}           # 벽 안쪽

# 이동 로봇이 들어가면 안 되는 곳. 지도에도 벽처럼 그려 Nav2가 피하게 한다.
ARM_AREA = {'x': (-0.45, 0.85), 'y': (-0.65, 0.30)}   # 로봇팔 작업 영역(상자가 놓이는 바닥 포함)
ZONE_C = {'x': (1.2, 2.0), 'y': (2.0, 2.6)}            # 사람 작업 구역: 출입 금지

# 배송 구역 (중심, 한 변 0.6 m 정사각형)
ZONES = {'A': (3.3, 2.1), 'B': (3.3, -0.6)}
ZONE_HALF = 0.3
DOCK = (0.45, 0.55, math.pi / 2)                      # 상하차 위치: 로봇 뒤쪽이 팔을 향한다

# TurtleBot3 Waffle Pi에 얹은 적재판(mobile46.launch.py가 모델에 더한다).
# 원래 윗판(높이 0.10 m)에 실으면 상자가 LiDAR 높이(0.13 m)에 걸려 앞을 가린다. 그래서 LiDAR 위
# 0.21 m에 26 cm 정사각형 판을 달았다. 슬롯은 base_footprint 기준 (x, y)
TRAY_X, TRAY_SIZE = -0.064, 0.26
DECK_Z = 0.213                                        # 적재판 윗면 높이(월드 z)
SLOTS = [(-0.064, 0.06), (-0.064, -0.06)]
TB3_RADIUS = 0.22


def slot_world(slot, pose):
    """로봇 자세 (x, y, yaw)에서 슬롯 중심의 월드 좌표."""
    sx, sy = SLOTS[slot]
    x, y, yaw = pose
    return (x + sx * math.cos(yaw) - sy * math.sin(yaw),
            y + sx * math.sin(yaw) + sy * math.cos(yaw))


def inside(p, area, margin=0.0):
    return (area['x'][0] - margin <= p[0] <= area['x'][1] + margin
            and area['y'][0] - margin <= p[1] <= area['y'][1] + margin)


def in_zone(p, zone, margin=0.0):
    cx, cy = ZONES[zone]
    return abs(p[0] - cx) <= ZONE_HALF + margin and abs(p[1] - cy) <= ZONE_HALF + margin
