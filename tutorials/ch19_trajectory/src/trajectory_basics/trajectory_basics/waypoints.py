"""궤적 만들기와 결과 해석 (ROS 의존 없음, 테스트하기 쉽게 분리)."""
from control_msgs.action import FollowJointTrajectory

UR_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
             'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

HOME = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
POSE_A = [0.8, -1.2, 1.2, -1.6, -1.57, 0.5]
POSE_B = [-0.8, -1.9, 1.9, -1.5, -1.57, -0.5]

# 경유점 (관절각, 도착 시각 s). 처음과 끝은 정지(속도 0)로 둔다.
DEFAULT_PLAN = [(HOME, 2.0), (POSE_A, 5.0), (POSE_B, 9.0), (HOME, 12.0)]

ERROR_NAMES = {
    getattr(FollowJointTrajectory.Result, n): n for n in (
        'SUCCESSFUL', 'INVALID_GOAL', 'INVALID_JOINTS', 'OLD_HEADER_TIMESTAMP',
        'PATH_TOLERANCE_VIOLATED', 'GOAL_TOLERANCE_VIOLATED')
}


def error_name(code):
    return ERROR_NAMES.get(code, f'UNKNOWN({code})')


def scale_plan(plan, factor):
    """도착 시각을 factor배로. factor < 1이면 같은 경로를 더 빨리 간다."""
    return [(q, t * factor) for q, t in plan]


def peak_joint_speed(plan, start):
    """경유점 사이를 직선으로 간다고 볼 때 필요한 최대 관절 속도(rad/s)."""
    prev_q, prev_t, peak = start, 0.0, 0.0
    for q, t in plan:
        dt = t - prev_t
        peak = max(peak, max(abs(a - b) for a, b in zip(q, prev_q)) / dt)
        prev_q, prev_t = q, t
    return peak


class ErrorTracker:
    """controller_state의 error를 관절별 최대 절댓값으로 모은다."""

    def __init__(self, n):
        self.max_abs = [0.0] * n
        self.samples = 0

    def add(self, errors):
        self.samples += 1
        self.max_abs = [max(m, abs(e)) for m, e in zip(self.max_abs, errors)]

    def worst(self):
        return max(self.max_abs) if self.samples else None
