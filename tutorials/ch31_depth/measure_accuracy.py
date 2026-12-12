#!/usr/bin/env python3
"""
3D 위치 추정 정확도 측정: 상자를 무작위 위치로 옮기고(gz set_pose), TF로 받은 추정값과 비교한다.

사전 실행: ros2 launch depth_basics depth_world.launch.py localize:=true [object_radius:=0.05]
사용법:   python3 measure_accuracy.py --trials 10 --seed 1 > results/accuracy.json
"""
import argparse
import json
import math
import random
import statistics
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros

BOX = 0.1                                    # 상자 한 변(m)
REGION = {'x': (0.7, 1.4), 'y': (-0.35, 0.35)}  # 카메라 시야 안 바닥 영역
COLORS = ['red', 'green', 'blue']


def set_pose(world, name, x, y, z, yaw):
    """Gazebo 서비스로 모델을 옮긴다(ROS를 거치지 않는 참값 쪽 경로)."""
    req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose',
                        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req', req],
                       capture_output=True, text=True, timeout=10)
    return 'data: true' in r.stdout


def random_layout(rng):
    """서로 0.2 m 이상 떨어진 세 위치."""
    while True:
        pts = [(rng.uniform(*REGION['x']), rng.uniform(*REGION['y'])) for _ in COLORS]
        if all(math.dist(a, b) >= 0.2 for i, a in enumerate(pts) for b in pts[i + 1:]):
            return pts


class Watcher(Node):
    """TF 버퍼만 가진 노드."""

    def __init__(self):
        super().__init__('accuracy_watcher', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)

    def estimate(self, frame, after_ns, timeout=5.0):
        """after_ns 이후에 방송된 world → frame 변환의 이동 성분. 없으면 None."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                t = self.buf.lookup_transform('world', frame, Time())
            except tf2_ros.TransformException:
                continue
            if Time.from_msg(t.header.stamp).nanoseconds > after_ns:
                p = t.transform.translation
                return (p.x, p.y, p.z)
        return None

    def settle(self, seconds):
        """시뮬레이션 시간으로 seconds만큼 기다린다."""
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=10)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--world', default='depth_world')
    args = ap.parse_args()
    rng = random.Random(args.seed)

    rclpy.init()
    n = Watcher()
    n.settle(1.0)
    rows = []
    for i in range(args.trials):
        layout = random_layout(rng)
        for color, (x, y) in zip(COLORS, layout):
            set_pose(args.world, f'{color}_box', x, y, BOX / 2, rng.uniform(-math.pi, math.pi))
        n.settle(0.5)
        moved = n.get_clock().now().nanoseconds
        for color, (x, y) in zip(COLORS, layout):
            est = n.estimate(f'object_{color}', moved)
            truth = (x, y, BOX / 2)
            row = {'trial': i, 'color': color, 'truth': [round(c, 4) for c in truth]}
            if est is None:
                row['found'] = False
            else:
                d = [e - t for e, t in zip(est, truth)]
                row.update(found=True, est=[round(c, 4) for c in est],
                           err=[round(c, 4) for c in d],
                           err_xy=round(math.hypot(d[0], d[1]), 4),
                           err_3d=round(math.sqrt(sum(c * c for c in d)), 4),
                           range_m=round(math.dist((0, 0, 0.9), truth), 3))
            rows.append(row)
    found = [r for r in rows if r['found']]

    def stat(key):
        v = [r[key] for r in found]
        return {'mean': round(statistics.mean(v), 4), 'max': round(max(v), 4)} if v else None

    summary = {'trials': args.trials, 'objects': len(rows), 'found': len(found),
               'err_xy': stat('err_xy'), 'err_3d': stat('err_3d'),
               'mean_err_xyz': [round(statistics.mean(r['err'][k] for r in found), 4)
                                for k in range(3)] if found else None}
    print(json.dumps({'summary': summary, 'rows': rows}, ensure_ascii=False, indent=1))
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
