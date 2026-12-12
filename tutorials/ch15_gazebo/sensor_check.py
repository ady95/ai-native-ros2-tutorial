#!/usr/bin/env python3
"""sensor_world 점검: 시뮬레이션 시간, 센서 주기, LiDAR 정면 거리, IMU를 측정해 JSON으로 출력한다.

사용법: python3 sensor_check.py [--wall]
  --wall  use_sim_time을 끄고 같은 측정을 한다(시간 기준 비교용)
"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan

TOPICS = {'/clock': Clock, '/scan': LaserScan, '/imu': Imu}


class SensorCheck(Node):
    def __init__(self, sim_time):
        super().__init__('sensor_check',
                         parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.counts = {t: 0 for t in TOPICS}
        self.last = {}
        for topic, typ in TOPICS.items():
            qos = 10 if topic == '/clock' else qos_profile_sensor_data
            self.create_subscription(typ, topic, self._cb(topic), qos)

    def _cb(self, topic):
        def cb(msg):
            self.counts[topic] += 1
            self.last[topic] = msg
        return cb

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9


def main():
    sim_time = '--wall' not in sys.argv
    rclpy.init()
    n = SensorCheck(sim_time)
    t0 = time.monotonic()
    while not all(n.counts.values()) and time.monotonic() - t0 < 60:
        rclpy.spin_once(n, timeout_sec=0.1)
    out = {'use_sim_time': sim_time, 'ready_wall_s': round(time.monotonic() - t0, 1),
           'node_clock_s': round(n.now_s(), 3)}

    base = dict(n.counts)
    c0, w0 = n.now_s(), time.monotonic()
    while time.monotonic() - w0 < 10.0:  # 벽시계 10초 동안 센다
        rclpy.spin_once(n, timeout_sec=0.05)
    clock_dt, wall_dt = n.now_s() - c0, time.monotonic() - w0
    out['node_clock_advance_s'] = round(clock_dt, 3)
    out['wall_s'] = round(wall_dt, 3)
    out['rate_hz_per_wall_s'] = {t: round((n.counts[t] - base[t]) / wall_dt, 1) for t in TOPICS}

    scan = n.last['/scan']
    front = [r for i, r in enumerate(scan.ranges)
             if abs(scan.angle_min + i * scan.angle_increment) < 0.02 and math.isfinite(r)]
    out['scan'] = {'frame_id': scan.header.frame_id, 'samples': len(scan.ranges),
                   'front_range_m': round(min(front), 3) if front else None,
                   'stamp_s': round(scan.header.stamp.sec + scan.header.stamp.nanosec / 1e9, 3)}
    imu = n.last['/imu']
    out['imu'] = {'frame_id': imu.header.frame_id, 'acc_z': round(imu.linear_acceleration.z, 3)}
    print(json.dumps(out, indent=2, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
