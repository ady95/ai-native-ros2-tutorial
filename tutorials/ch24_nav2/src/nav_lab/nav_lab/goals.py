"""목표 파일 읽기와 자세 계산. ROS 없이 테스트할 수 있게 분리했다."""
import math

import yaml


def load_goals(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    goals = data.get('goals') or []
    for i, g in enumerate(goals):
        missing = {'x', 'y'} - g.keys()
        if missing:
            raise ValueError(f'goals[{i}]에 {sorted(missing)}가 없습니다')
        g.setdefault('name', f'goal{i}')
        g.setdefault('yaw', 0.0)
    return data.get('initial'), goals


def yaw_to_quat(yaw_deg):
    """평면 회전(도)을 쿼터니언 (z, w)로 바꾼다."""
    h = math.radians(yaw_deg) / 2
    return math.sin(h), math.cos(h)
