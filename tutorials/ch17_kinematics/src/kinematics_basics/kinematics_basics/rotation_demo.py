"""회전 표현 비교: 같은 회전을 RPY·회전 행렬·쿼터니언으로 바꿔 보고, 짐벌 락을 확인한다."""
import math

from kinematics_basics import rotations as rot
import numpy as np


def deg(rpy):
    return '(' + ', '.join(f'{math.degrees(a):7.2f}' for a in rpy) + ')'


def main():
    np.set_printoptions(precision=4, suppress=True)
    rpy = (math.radians(10), math.radians(20), math.radians(30))
    q = rot.quat_from_rpy(*rpy)
    print('== 1. RPY(10°, 20°, 30°)의 세 가지 표현')
    print('회전 행렬:\n', rot.rpy_to_matrix(*rpy))
    print('쿼터니언 (x, y, z, w):', tuple(round(c, 4) for c in q))
    print('쿼터니언 → RPY(도):', deg(rot.quat_to_rpy(q)))

    print('\n== 2. 회전 순서를 바꾸면 결과가 다르다')
    a = rot.rot_z(math.radians(90)) @ rot.rot_x(math.radians(90))
    b = rot.rot_x(math.radians(90)) @ rot.rot_z(math.radians(90))
    print('Rz(90)·Rx(90)과 Rx(90)·Rz(90)이 같은가:', np.allclose(a, b))

    print('\n== 3. 짐벌 락: pitch = 90°이면 roll과 yaw가 섞인다')
    r1 = rot.rpy_to_matrix(math.radians(10), math.radians(90), math.radians(20))
    r2 = rot.rpy_to_matrix(math.radians(0), math.radians(90), math.radians(10))
    print('RPY(10, 90, 20)과 RPY(0, 90, 10)이 같은 회전인가:', np.allclose(r1, r2))
    print('행렬 → RPY(도):', deg(rot.matrix_to_rpy(r1)))

    print('\n== 4. q와 -q는 같은 회전')
    neg = tuple(-c for c in q)
    print('각도 차이(도):', round(math.degrees(rot.quat_angle_between(q, neg)), 6))

    print('\n== 5. 쿼터니언 곱으로 회전 합치기: yaw 30° 두 번 = yaw 60°')
    q30 = rot.quat_from_rpy(0, 0, math.radians(30))
    print('yaw(도):', round(math.degrees(rot.yaw_from_quat(rot.quat_multiply(q30, q30))), 6))


if __name__ == '__main__':
    main()
