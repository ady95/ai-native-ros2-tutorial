"""픽셀 ↔ 3D 변환과 TF 적용을 확인한다."""
import math

from depth_basics.geometry import (apply_transform, deproject, project, push_along_ray,
                                   robust_depth)
import numpy as np

# 640×480, 수평 시야 1.047 rad 카메라의 내부 파라미터(fx = 320 / tan(0.5235))
FX = 320 / math.tan(1.047 / 2)
K = [FX, 0.0, 320.0, 0.0, FX, 240.0, 0.0, 0.0, 1.0]


def test_center_pixel_is_on_optical_axis():
    assert deproject(320, 240, 2.0, K) == (0.0, 0.0, 2.0)


def test_right_and_down_are_positive_x_and_y():
    x, y, z = deproject(420, 340, 1.5, K)
    assert x > 0 and y > 0 and z == 1.5


def test_project_inverts_deproject():
    p = deproject(123.4, 456.7, 0.8, K)
    u, v = project(*p, K)
    assert abs(u - 123.4) < 1e-9 and abs(v - 456.7) < 1e-9


def test_push_along_ray_adds_distance():
    p = push_along_ray((0.3, 0.4, 1.2), 0.05)
    assert abs(math.dist((0, 0, 0), p) - (math.dist((0, 0, 0), (0.3, 0.4, 1.2)) + 0.05)) < 1e-12


def test_robust_depth_ignores_nan_inf_and_edges():
    d = np.full((100, 100), np.inf, np.float32)
    d[40:60, 40:60] = 1.0
    d[50, 50] = np.nan
    assert robust_depth(d, 50, 50, 20, 20) == 1.0
    assert robust_depth(np.full((10, 10), np.inf, np.float32), 5, 5, 4, 4) is None


def test_optical_to_world_for_downward_camera():
    # 카메라 몸체: 높이 1 m에서 정확히 아래(pitch 90°). 광학 좌표계는 몸체에 roll -90°, yaw -90°.
    # 이 둘을 합친 world → 광학 회전을 쿼터니언으로 만든다.
    def q_rpy(r, p, y):
        cr, sr = math.cos(r / 2), math.sin(r / 2)
        cp, sp = math.cos(p / 2), math.sin(p / 2)
        cy, sy = math.cos(y / 2), math.sin(y / 2)
        return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)

    def q_mul(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)

    q = q_mul(q_rpy(0, math.pi / 2, 0), q_rpy(-math.pi / 2, 0, -math.pi / 2))
    # 광축 위 1 m 앞 = 바닥(0, 0, 0)
    p = apply_transform((0, 0, 1.0), q, (0, 0, 1.0))
    assert all(abs(c) < 1e-9 for c in p)
    # 영상의 '아래(+y)'는 카메라 몸체가 내려다볼 때 world의 -x 방향
    p = apply_transform((0, 0, 1.0), q, (0, 0.2, 1.0))
    assert abs(p[0] + 0.2) < 1e-9 and abs(p[1]) < 1e-9 and abs(p[2]) < 1e-9
