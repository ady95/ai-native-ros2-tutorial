"""UR5e 정기구학(DH 파라미터)과 수치 역기구학.

DH 값은 Universal Robots가 공개한 UR5e 표준 DH 파라미터다.
기준 좌표계는 ur_description의 `base` 프레임, 끝점은 `tool0` 프레임과 같다.
"""
import math

import numpy as np

# i번째 관절: T_i = Rz(theta_i) · Tz(d_i) · Tx(a_i) · Rx(alpha_i)
UR5E_DH = {
    'd': [0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996],
    'a': [0.0, -0.425, -0.3922, 0.0, 0.0, 0.0],
    'alpha': [math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0],
}

JOINT_NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


def dh_matrix(theta, d, a, alpha):
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def forward(q, dh=UR5E_DH):
    """관절각 6개 → base에서 본 tool0의 4×4 변환 행렬."""
    t = np.eye(4)
    for i, theta in enumerate(q):
        t = t @ dh_matrix(theta, dh['d'][i], dh['a'][i], dh['alpha'][i])
    return t


def rotation_error(r_target, r_now):
    """r_now를 r_target으로 돌리는 회전을 회전 벡터(축 × 각도)로."""
    r = r_target @ r_now.T
    cos_a = max(-1.0, min(1.0, (np.trace(r) - 1) / 2))
    angle = math.acos(cos_a)
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return axis / (2 * math.sin(angle)) * angle


def pose_error(t_target, t_now):
    return np.concatenate([t_target[:3, 3] - t_now[:3, 3],
                           rotation_error(t_target[:3, :3], t_now[:3, :3])])


def jacobian(q, eps=1e-6):
    """수치 야코비안 6×6: 관절을 조금씩 움직였을 때 끝점 위치·자세가 얼마나 바뀌는지."""
    t0 = forward(q)
    j = np.zeros((6, 6))
    for i in range(6):
        dq = np.array(q, dtype=float)
        dq[i] += eps
        j[:, i] = pose_error(forward(dq), t0) / eps
    return j


def manipulability(q):
    """조작성 지수 sqrt(det(J Jᵀ)). 0에 가까울수록 특이점에 가깝다."""
    j = jacobian(q)
    return math.sqrt(max(0.0, np.linalg.det(j @ j.T)))


def inverse(t_target, q_seed, iters=300, damping=0.05, tol=1e-6):
    """감쇠 최소제곱(damped least squares) 수치 역기구학.

    시작값(q_seed)에서 출발해 오차가 줄어드는 쪽으로 관절을 조금씩 움직인다.
    반환: (관절각, 수렴 여부, 반복 횟수)
    """
    q = np.array(q_seed, dtype=float)
    for k in range(iters):
        err = pose_error(t_target, forward(q))
        if np.linalg.norm(err) < tol:
            return wrap(q), True, k
        j = jacobian(q)
        dq = j.T @ np.linalg.solve(j @ j.T + damping ** 2 * np.eye(6), err)
        q += dq
    return wrap(q), False, iters


def wrap(q):
    """각도를 -π~π로."""
    return (np.asarray(q) + math.pi) % (2 * math.pi) - math.pi
