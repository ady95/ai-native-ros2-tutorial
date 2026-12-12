"""UR5e 역기구학: 같은 목표 자세에 여러 해가 있고, 특이점 근처에서는 조작성이 0에 가까워진다."""
import math

from kinematics_basics import ur_kinematics as ur
import numpy as np


def fmt(q):
    return '[' + ', '.join(f'{math.degrees(a):7.1f}' for a in q) + ']'


def same(q1, q2):
    """-180°와 180°처럼 한 바퀴 차이는 같은 해로 본다."""
    return np.all(np.abs(ur.wrap(np.asarray(q1) - np.asarray(q2))) < 1e-3)


def main():
    np.set_printoptions(precision=4, suppress=True)
    q_ref = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
    target = ur.forward(q_ref)
    print('== 목표: q_ref', fmt(q_ref), '의 tool0 위치(m)', target[:3, 3].round(4))

    seeds = {
        '팔꿈치 위 시작': [0.3, -1.2, 1.2, -1.5, -1.5, 0.3],
        '팔꿈치 아래 시작': [0.0, -0.1, -1.6, 0.1, -1.5, 0.0],
        '손목 뒤집힌 시작': [0.0, -1.5, 1.5, -1.5, 1.5, 3.0],
        '어깨 반대편 시작': [3.0, -1.5, -1.5, -1.5, 1.5, 0.0],
    }
    print('\n== 시작값에 따라 다른 해로 수렴한다 (관절각, 도)')
    found = []
    for name, seed in seeds.items():
        q, ok, k = ur.inverse(target, seed)
        err = np.linalg.norm(ur.pose_error(target, ur.forward(q)))
        print(f'{name:12s} 수렴={ok} 반복={k:3d} 오차={err:.1e}  q={fmt(q)}')
        if ok and not any(same(q, f) for f in found):
            found.append(q)
    print('서로 다른 해:', len(found), '개')

    rng = np.random.default_rng(1)
    for _ in range(300):
        q, ok, _ = ur.inverse(target, rng.uniform(-math.pi, math.pi, 6))
        if ok and not any(same(q, f) for f in found):
            found.append(q)
    print('무작위 시작값 300개까지 더해 찾은 해:', len(found), '개')

    print('\n== 특이점: wrist_2(5번째 관절)가 0에 가까워지면 조작성이 0으로')
    for w2 in (-1.57, -0.5, -0.1, -0.01, 0.0):
        q = [0.0, -1.57, 1.57, -1.57, w2, 0.0]
        print(f'wrist_2 = {math.degrees(w2):7.2f}°  조작성 = {ur.manipulability(q):.5f}')


if __name__ == '__main__':
    main()
