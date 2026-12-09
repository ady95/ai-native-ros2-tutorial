"""시뮬레이터 없이 시험할 수 있는 기하 계산."""
import math

CUP_LEN = 0.05      # tool0 → 흡착컵 끝 (urdf/ur_suction.urdf.xacro와 같게)
BOX = 0.05          # 상자 한 변


def tool0_z_for_tip(tip_z):
    """공구가 아래를 향할 때, 컵 끝이 tip_z에 오려면 tool0는 CUP_LEN 위에 있어야 한다."""
    return tip_z + CUP_LEN


def tilt_deg(qx, qy, qz, qw):
    """정육면체 기울기: 세계 z축과 가장 가까운 상자 축 사이 각도(어느 면으로 놓여도 0)."""
    zx = 2 * (qx * qz - qw * qy)
    zy = 2 * (qy * qz + qw * qx)
    zz = 1 - 2 * (qx * qx + qy * qy)
    return math.degrees(math.acos(min(1.0, max(abs(zx), abs(zy), abs(zz)))))


def parse_xy(values, name):
    """파라미터 [x, y]를 검사해 튜플로 돌려준다."""
    if len(values) != 2 or not all(math.isfinite(v) for v in values):
        raise ValueError(f'{name} must be [x, y], got {list(values)}')
    return float(values[0]), float(values[1])
