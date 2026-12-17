"""
39장: UR5e 정기구학(FK). 관절각 → 각 관절 원점과 공구 끝(tool0)의 위치 (ROS 없이 돈다).

좌표는 ur_description의 base_link 기준(m)이다. DH 기준 프레임(base)은 base_link를 z축으로
180도 돌린 것이므로 마지막에 x, y 부호를 바꾼다. 39-2에서 tf2와 비교해 오차를 쟀다.
"""
import math

# UR5e DH 파라미터 (Universal Robots 공개 값)
D = (0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996)
A = (0.0, -0.425, -0.3922, 0.0, 0.0, 0.0)
ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)


def _matmul(m, n):
    return [[sum(m[i][k] * n[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _dh(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return [[ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]]


def frames(q):
    """관절각 6개 → [어깨, 팔꿈치, 손목1, 손목2, 손목3, tool0] 원점 좌표 (x, y, z) 목록."""
    t = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    out = []
    for i in range(6):
        t = _matmul(t, _dh(q[i], D[i], A[i], ALPHA[i]))
        out.append((-t[0][3], -t[1][3], t[2][3]))      # base → base_link (z축 180도)
    return out


def tool_position(q):
    return frames(q)[-1]


def link_points(q, step=0.1):
    """충돌 검사용 점들: 관절 원점 사이를 step(m) 간격으로 채운다. 받침대(어깨까지)는 뺀다."""
    pts = frames(q)
    out = [pts[0]]
    for p, r in zip(pts, pts[1:]):
        n = max(1, int(math.dist(p, r) / step))
        out += [tuple(p[k] + (r[k] - p[k]) * i / n for k in range(3)) for i in range(1, n + 1)]
    return out
