#!/usr/bin/env python3
"""
TF로 방송된 물체 좌표계를 읽어 집을 목표로 쓰는 쪽의 예(31-3).

물체가 시야에서 사라지면 TF에는 마지막 값이 그대로 남는다. 그래서 변환의 시각을 보고
max_age보다 오래된 값은 쓰지 않는다.

사용법: python3 pick_target.py red [--max-age 0.5] [--watch 10]
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros


class PickTarget(Node):
    """world → object_<색> 변환을 조회한다."""

    def __init__(self):
        super().__init__('pick_target', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)

    def lookup(self, frame, max_age):
        """(x, y, z, 나이 s) 또는 이유 문자열."""
        try:
            t = self.buf.lookup_transform('world', frame, Time())
        except tf2_ros.TransformException as e:
            return f'변환 없음: {type(e).__name__}'
        age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds / 1e9
        p = t.transform.translation
        if age > max_age:
            return f'오래된 값({age:.1f} s 전, 마지막 위치 {p.x:.3f}, {p.y:.3f}) — 사용하지 않음'
        return (p.x, p.y, p.z, age)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('color')
    ap.add_argument('--max-age', type=float, default=0.5)
    ap.add_argument('--watch', type=float, default=0.0, help='이 시간(s) 동안 1초마다 다시 조회')
    args = ap.parse_args()
    rclpy.init()
    n = PickTarget()
    # 시뮬레이션 시계(/clock)를 받기 전에는 now()가 0이라 나이를 잘못 계산한다
    while n.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(n, timeout_sec=0.05)
    end = time.monotonic() + (args.watch or 5.0)
    while time.monotonic() < end:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            rclpy.spin_once(n, timeout_sec=0.05)
        r = n.lookup(f'object_{args.color}', args.max_age)
        if isinstance(r, tuple):
            print(f'목표 object_{args.color}: x={r[0]:.3f} y={r[1]:.3f} z={r[2]:.3f} '
                  f'(나이 {r[3]:.2f} s)', flush=True)
        else:
            print(f'object_{args.color}: {r}', flush=True)
        # 한 번만 조회할 때도 막 시작한 노드는 /tf 구독이 연결되기까지 1~2초 걸린다
        if not args.watch and not (isinstance(r, str) and r.startswith('변환 없음')):
            break
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
