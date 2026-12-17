"""
35장 공통 계약: 애플리케이션이 시뮬레이터에 기대하는 이름과 값.

애플리케이션과 계약 점검은 이 파일만 보고, 어느 시뮬레이터인지는 모른다.
"""
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
ACTION = '/joint_trajectory_controller/follow_joint_trajectory'
CONTROLLERS = ('joint_state_broadcaster', 'joint_trajectory_controller')
BASE_FRAME, TOOL_FRAME = 'base_link', 'tool0'
MIN_JOINT_STATE_HZ = 20.0
GOAL_TOL = 0.02           # rad. 제어기 설정의 goal 허용 오차와 같다

HOME = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
# 집기-놓기 흉내: 집기 위 → 집기 → 집기 위 → 놓기 위 → 놓기 → 놓기 위 → home
PICK_PLACE = [
    [0.0, -1.2, 1.5, -1.87, -1.57, 0.0],
    [0.0, -1.0, 1.6, -2.17, -1.57, 0.0],
    [0.0, -1.2, 1.5, -1.87, -1.57, 0.0],
    [1.2, -1.2, 1.5, -1.87, -1.57, 0.0],
    [1.2, -1.0, 1.6, -2.17, -1.57, 0.0],
    [1.2, -1.2, 1.5, -1.87, -1.57, 0.0],
    HOME,
]


def make_trajectory(points, seg_time=2.0):
    """관절 목표 목록을 seg_time 간격의 JointTrajectory로 만든다."""
    traj = JointTrajectory(joint_names=list(JOINTS))
    for i, q in enumerate(points, start=1):
        t = seg_time * i
        traj.points.append(JointTrajectoryPoint(
            positions=[float(v) for v in q],
            velocities=[0.0] * len(JOINTS),
            time_from_start=Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)))))
    return traj


def joint_error(names, positions, target):
    """JointState의 이름·위치와 목표(JOINTS 순서)의 최대 절대 오차. 관절이 빠지면 None."""
    pos = dict(zip(names, positions))
    if not all(j in pos for j in JOINTS):
        return None
    return max(abs(pos[j] - q) for j, q in zip(JOINTS, target))


def rate_hz(stamps):
    """수신 시각(초) 목록에서 평균 주기(Hz)를 구한다."""
    if len(stamps) < 2 or stamps[-1] <= stamps[0]:
        return 0.0
    return (len(stamps) - 1) / (stamps[-1] - stamps[0])
