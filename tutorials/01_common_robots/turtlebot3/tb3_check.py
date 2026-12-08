#!/usr/bin/env python3
"""TurtleBot3 Gazebo 점검: RTF, 센서 주기, 주행 반응, TF를 측정해 JSON으로 출력한다.

사전 실행: ros2 launch ./tb3_headless.launch.py
사용법:   python3 tb3_check.py
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

TOPICS = {
    '/clock': Clock, '/scan': LaserScan, '/imu': Imu, '/camera/image_raw': Image,
    '/camera/camera_info': CameraInfo, '/odom': Odometry, '/joint_states': JointState,
}
TF_PAIRS = [('odom', 'base_footprint'), ('base_footprint', 'base_link'),
            ('base_link', 'base_scan'), ('base_link', 'imu_link'), ('base_link', 'camera_link')]
MEASURE_SIM_S = 10.0
DRIVE_V, DRIVE_SIM_S = 0.2, 3.0


class Tb3Check(Node):
    def __init__(self):
        super().__init__('tb3_check', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.counts = {t: 0 for t in TOPICS}
        self.last = {}
        for topic, typ in TOPICS.items():
            qos = 10 if topic == '/clock' else qos_profile_sensor_data
            self.create_subscription(typ, topic, self._cb(topic), qos)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _cb(self, topic):
        def cb(msg):
            self.counts[topic] += 1
            self.last[topic] = msg
        return cb

    def sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def spin_for_sim(self, sec, during=None):
        end = self.sim_now() + sec
        while self.sim_now() < end:
            if during:
                during()
            rclpy.spin_once(self, timeout_sec=0.02)

    def scan_stats(self):
        s = self.last.get('/scan')
        vals = [r for r in s.ranges if math.isfinite(r) and s.range_min <= r <= s.range_max]
        return {'valid_points': len(vals), 'min_m': round(min(vals), 3) if vals else None}


def main():
    rclpy.init()
    n = Tb3Check()
    out = {}
    t0 = time.monotonic()
    while n.counts['/clock'] == 0 and time.monotonic() - t0 < 120:
        rclpy.spin_once(n, timeout_sec=0.1)
    # 센서가 모두 들어올 때까지 대기
    while not all(n.counts[t] for t in TOPICS) and time.monotonic() - t0 < 120:
        rclpy.spin_once(n, timeout_sec=0.1)
    out['ready_wall_s'] = round(time.monotonic() - t0, 1)
    out['missing_topics'] = [t for t in TOPICS if n.counts[t] == 0]

    # 주기·RTF 측정
    base = dict(n.counts)
    sim0, w0 = n.sim_now(), time.monotonic()
    n.spin_for_sim(MEASURE_SIM_S)
    sim_dt, wall_dt = n.sim_now() - sim0, time.monotonic() - w0
    out['rtf'] = round(sim_dt / wall_dt, 3)
    out['rate_hz'] = {t: round((n.counts[t] - base[t]) / sim_dt, 1) for t in TOPICS}

    scan = n.last['/scan']
    cam = n.last['/camera/image_raw']
    out['frames'] = {'scan': scan.header.frame_id, 'imu': n.last['/imu'].header.frame_id,
                     'camera': cam.header.frame_id, 'odom_child': n.last['/odom'].child_frame_id}
    out['scan'] = {'samples': len(scan.ranges), 'range': [scan.range_min, scan.range_max],
                   **n.scan_stats()}
    out['camera'] = {'size': [cam.width, cam.height], 'encoding': cam.encoding}
    out['imu_acc_z'] = round(n.last['/imu'].linear_acceleration.z, 2)

    # 주행: 0.2 m/s로 3 s 전진 후 정지
    p0 = n.last['/odom'].pose.pose.position
    scan0 = n.scan_stats()

    def send(v):
        def f():
            m = TwistStamped()
            m.header.stamp = n.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x = v
            n.pub.publish(m)
        return f
    n.spin_for_sim(DRIVE_SIM_S, during=send(DRIVE_V))
    n.spin_for_sim(1.5, during=send(0.0))
    p1 = n.last['/odom'].pose.pose.position
    out['drive'] = {'cmd_m': DRIVE_V * DRIVE_SIM_S,
                    'odom_dist_m': round(math.dist((p0.x, p0.y), (p1.x, p1.y)), 3),
                    'scan_min_before_m': scan0['min_m'], 'scan_min_after_m': n.scan_stats()['min_m']}

    out['tf'] = {}
    for parent, child in TF_PAIRS:
        try:
            n.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            out['tf'][f'{parent}->{child}'] = True
        except Exception as e:  # noqa: BLE001
            out['tf'][f'{parent}->{child}'] = type(e).__name__
    print(json.dumps(out, indent=2, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
