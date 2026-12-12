#!/usr/bin/env python3
"""obstacle_monitor 독립 점검기 — 노드 코드를 import하지 않고 토픽만으로 판정한다.

사용법: (작업 공간을 빌드하고 install/setup.bash를 불러온 셸에서)
    python3 check_obstacle_monitor.py [결과.json]
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


def make_scan(angle_min, n, ranges_by_deg, default=2.0):
    """angle_min부터 n개 빔(1도 간격)짜리 스캔. ranges_by_deg: {각도(도): 거리}."""
    inc = 2.0 * math.pi / n
    ranges = [default] * n
    for deg, r in ranges_by_deg.items():
        target = math.radians(deg)
        i = round(((target - angle_min) % (2 * math.pi)) / inc) % n
        ranges[i] = r
    msg = LaserScan()
    msg.header.frame_id = 'base_scan'
    msg.angle_min, msg.angle_increment = angle_min, inc
    msg.angle_max = angle_min + inc * (n - 1)
    msg.range_min, msg.range_max = 0.12, 3.5
    msg.ranges = ranges
    return msg


class Probe(Node):

    def __init__(self):
        super().__init__('obstacle_probe')
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.dist, self.warn = [], []
        self.create_subscription(Float32, '/obstacle/min_distance',
                                 lambda m: self.dist.append((time.monotonic(), m.data)), 10)
        self.create_subscription(Bool, '/obstacle/warning',
                                 lambda m: self.warn.append((time.monotonic(), m.data)), 10)

    def run_case(self, scan, seconds=1.5, rate=10.0):
        self.dist.clear()
        self.warn.clear()
        end = time.monotonic() + seconds
        nxt = time.monotonic()
        while time.monotonic() < end:
            if time.monotonic() >= nxt:
                scan.header.stamp = self.get_clock().now().to_msg()
                self.pub.publish(scan)
                nxt += 1.0 / rate
            rclpy.spin_once(self, timeout_sec=0.01)
        t0 = end - seconds + 0.5        # 앞 0.5초는 연결 대기로 보고 버린다
        d = [v for t, v in self.dist if t >= t0]
        w = [v for t, v in self.warn if t >= t0]
        return d, w


def start_node(params):
    args = ['ros2', 'run', 'obstacle_monitor', 'obstacle_monitor', '--ros-args']
    for k, v in params.items():
        args += ['-p', f'{k}:={v}']
    return subprocess.Popen(args, start_new_session=True,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def stop_node(proc):
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=5)
    except Exception:
        os.killpg(proc.pid, signal.SIGKILL)


def near(a, b, tol=1e-3):
    return (math.isinf(a) and math.isinf(b)) or abs(a - b) <= tol


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else None
    rclpy.init()
    probe = Probe()
    results = []

    def check(name, scan, exp_dist, exp_warn):
        d, w = probe.run_case(scan)
        ok = bool(d) and bool(w) and all(near(x, exp_dist) for x in d) \
            and all(x == exp_warn for x in w)
        results.append({'case': name, 'pass': ok, 'expected': [str(exp_dist), exp_warn],
                        'got_last': [str(d[-1]) if d else None, w[-1] if w else None],
                        'n_dist': len(d), 'n_warn': len(w)})

    tb3 = 0.0              # TurtleBot3처럼 0~2π 스캔
    centered = -math.pi    # -π~π 스캔
    proc = start_node({})
    time.sleep(2.0)
    try:
        check('front_obstacle_wraparound', make_scan(tb3, 360, {-10: 0.3}), 0.3, True)
        check('front_obstacle_left_edge', make_scan(tb3, 360, {29: 0.4}), 0.4, True)
        check('side_obstacle_ignored', make_scan(tb3, 360, {90: 0.3, -45: 0.2}), 2.0, False)
        check('invalid_values_ignored',
              make_scan(tb3, 360, {0: float('inf'), 5: float('nan'), -5: 0.05, 10: 1.0}),
              1.0, False)
        all_bad = make_scan(tb3, 360, {})
        all_bad.ranges = [float('inf')] * 360
        check('no_valid_front', all_bad, float('inf'), False)
        check('centered_scan', make_scan(centered, 360, {0: 0.45, 180: 0.1}), 0.45, True)
        # 주기: 10 Hz 스캔에 1:1로 응답하는지
        d, w = probe.run_case(make_scan(tb3, 360, {}), seconds=3.0)
        rate_ok = 22 <= len(d) <= 28 and 22 <= len(w) <= 28
        results.append({'case': 'rate_matches_scan', 'pass': rate_ok,
                        'n_dist_2_5s': len(d), 'n_warn_2_5s': len(w)})
    finally:
        stop_node(proc)
    proc = start_node({'warn_distance': 1.5, 'front_angle_deg': 120.0})
    time.sleep(2.0)
    try:
        check('param_warn_distance', make_scan(tb3, 360, {20: 1.2}), 1.2, True)
        check('param_front_angle', make_scan(tb3, 360, {55: 0.8, 90: 0.3}), 0.8, True)
    finally:
        stop_node(proc)
    probe.destroy_node()
    rclpy.shutdown()

    passed = sum(r['pass'] for r in results)
    summary = {'passed': passed, 'total': len(results), 'results': results}
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    if out:
        with open(out, 'w') as f:
            json.dump(summary, f, ensure_ascii=False, indent=1)
    sys.exit(0 if passed == len(results) else 1)


if __name__ == '__main__':
    main()
