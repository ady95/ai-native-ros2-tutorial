"""
39-2: kinematics.py의 FK를 시뮬레이터 TF(base_link → tool0)와 비교한다.

    python3 fk_check.py          # 자세 몇 개로 팔을 옮기며 차이(mm)를 출력
"""
import math
import os
import sys
import time

from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ch37_tool_calling'))
from kinematics import tool_position  # noqa: E402, I100
from ros_tools import make_tools  # noqa: E402
from tool_schema import JOINTS, POSES  # noqa: E402

TESTS = [POSES['home'], POSES['pick_above'], POSES['place_above'],
         [0.5, -1.0, 1.2, -1.0, 0.8, 0.3], [-1.0, -2.0, 2.0, -2.5, 1.5, -1.0]]


def main():
    tools = make_tools()
    buf = Buffer()
    TransformListener(buf, tools, spin_thread=False)
    worst = 0.0
    for q in TESTS:
        d = max(abs(tools.joints[j] - v) for j, v in zip(JOINTS, q))
        tools._send(q, max(2.0, d / 0.8))
        time.sleep(1.0)
        now = [tools.joints[j] for j in JOINTS]
        tf = buf.lookup_transform('base_link', 'tool0', Time()).transform.translation
        fk = tool_position(now)
        err = math.dist(fk, (tf.x, tf.y, tf.z)) * 1000
        worst = max(worst, err)
        print(f'q={[round(v, 2) for v in now]} tf=({tf.x:.3f}, {tf.y:.3f}, {tf.z:.3f}) '
              f'fk=({fk[0]:.3f}, {fk[1]:.3f}, {fk[2]:.3f}) diff={err:.1f} mm')
    print(f'worst {worst:.1f} mm')
    tools.close()


if __name__ == '__main__':
    main()
