#!/usr/bin/env python3
"""PoC 1 평가기 — 실행 중인 tb3_patrol을 계약대로 관찰한다(평가 대상 코드를 import하지 않는다).

확인: 상태 순서(NAVIGATING/REACHED/FAILED/FINISHED), 마지막 지점까지 거리(TF map→base_footprint),
/patrol/min_front_range 발행 주기와 값(평가기가 /scan으로 직접 계산한 값과 비교).

사용법: python3 monitor.py --waypoints 1.8 -0.45 0.5 1.7 --timeout 400
"""
import argparse
import json
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

RANGE_TOL = 0.05
RATE_MIN_HZ = 5.0
RATE_WINDOW_SIM_S = 20.0


def expected_front(scan, half=math.radians(30.0)):
    best = math.inf
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
            continue
        a = scan.angle_min + i * scan.angle_increment
        if abs(math.atan2(math.sin(a), math.cos(a))) <= half + 1e-9:
            best = min(best, r)
    return best


class Monitor(Node):
    def __init__(self):
        super().__init__('poc1_monitor', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.statuses = []
        self.range_times = []
        self.range_diffs = []
        self.last_scan = None
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/patrol/status', self.on_status, qos)
        self.create_subscription(Float32, '/patrol/min_front_range', self.on_range, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_status(self, msg):
        self.statuses.append((round(time.monotonic(), 1), msg.data))

    def on_scan(self, msg):
        self.last_scan = msg

    def on_range(self, msg):
        self.range_times.append(self.sim_now())
        if self.last_scan is not None:
            exp = expected_front(self.last_scan)
            got = msg.data
            if math.isinf(exp) and math.isinf(got):
                self.range_diffs.append(0.0)
            elif math.isfinite(exp) and math.isfinite(got):
                self.range_diffs.append(abs(exp - got))
            else:
                self.range_diffs.append(math.inf)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--waypoints', type=float, nargs='+', required=True)
    ap.add_argument('--timeout', type=float, default=400.0)
    args = ap.parse_args()
    points = list(zip(args.waypoints[0::2], args.waypoints[1::2]))

    rclpy.init()
    n = Monitor()
    t0 = time.monotonic()
    finished_at = None
    while time.monotonic() - t0 < args.timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
        if any(s == 'FINISHED' for _, s in n.statuses):
            finished_at = time.monotonic() - t0
            break
    # 끝난 뒤 위치·센서를 조금 더 관찰
    end = time.monotonic() + 3.0
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)

    out = {'waypoints': [list(p) for p in points]}
    texts = [s for _, s in n.statuses]
    out['status_log'] = n.statuses
    reached = sorted({int(s.split()[1]) for s in texts if s.startswith('REACHED ')})
    failed = sorted({int(s.split()[1]) for s in texts if s.startswith('FAILED ')})
    out['finished_wall_s'] = round(finished_at, 1) if finished_at is not None else None
    out['reached'], out['failed'] = reached, failed

    try:
        t = n.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        out['final_dist_m'] = round(math.dist((t.translation.x, t.translation.y), points[-1]), 3)
    except Exception as e:  # noqa: BLE001
        out['final_dist_m'] = None
        out['tf_error'] = type(e).__name__

    times = n.range_times
    if len(times) >= 2:
        w_end = min(times[0] + RATE_WINDOW_SIM_S, times[-1])
        cnt = sum(1 for x in times if times[0] <= x <= w_end)
        out['range_rate_hz'] = round((cnt - 1) / (w_end - times[0]), 2) if w_end > times[0] else None
    else:
        out['range_rate_hz'] = 0.0
    diffs = [d for d in n.range_diffs]
    out['range_samples'] = len(diffs)
    out['range_within_tol_ratio'] = (round(sum(d <= RANGE_TOL for d in diffs) / len(diffs), 3)
                                     if diffs else 0.0)
    finite = [d for d in diffs if math.isfinite(d)]
    out['range_median_diff_m'] = round(statistics.median(finite), 4) if finite else None

    out['checks'] = {
        'finished_in_time': finished_at is not None,
        'all_reached': reached == list(range(len(points))),
        'final_dist_ok': out['final_dist_m'] is not None and out['final_dist_m'] <= 0.3,
        'range_rate_ok': (out['range_rate_hz'] or 0) >= RATE_MIN_HZ,
        # 메시지와 비교에 쓴 스캔의 시점이 어긋날 수 있어, 표본 90 % 이상이 허용 오차 안이면 통과
        'range_value_ok': out['range_within_tol_ratio'] >= 0.9,
    }
    print(json.dumps(out, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
