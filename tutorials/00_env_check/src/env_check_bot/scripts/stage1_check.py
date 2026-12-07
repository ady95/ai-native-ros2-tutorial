#!/usr/bin/env python3
"""1단계 환경 점검: /clock, 센서 주기, 제어기 반응, TF를 측정해 JSON으로 출력한다.

ros2 run env_check_bot stage1_check.py --ros-args -p use_sim_time:=true
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

TOPICS = {
    '/clock': (Clock, 'clock'),
    '/scan': (LaserScan, 'sensor'),
    '/imu': (Imu, 'sensor'),
    '/camera/image_raw': (Image, 'sensor'),
    '/camera/camera_info': (CameraInfo, 'sensor'),
    '/joint_states': (JointState, 'default'),
    '/diff_drive_controller/odom': (Odometry, 'default'),
}
CMD_TOPIC = '/diff_drive_controller/cmd_vel'


class Stage1Check(Node):
    def __init__(self):
        super().__init__('stage1_check')
        self.counts = {t: 0 for t in TOPICS}
        self.last = {}
        for topic, (msg_type, kind) in TOPICS.items():
            qos = qos_profile_sensor_data if kind == 'sensor' else 10
            self.create_subscription(msg_type, topic, self._cb(topic), qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _cb(self, topic):
        def cb(msg):
            self.counts[topic] += 1
            self.last[topic] = msg
        return cb

    def sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def spin_for_sim(self, sim_seconds, timeout_wall=120.0):
        start_sim, start_wall = self.sim_now(), time.monotonic()
        while self.sim_now() - start_sim < sim_seconds:
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.monotonic() - start_wall > timeout_wall:
                break
        return self.sim_now() - start_sim, time.monotonic() - start_wall


def main():
    rclpy.init()
    node = Stage1Check()
    result = {}

    # 1) /clock 수신 대기 (sim time이 0에서 벗어날 때까지)
    t0 = time.monotonic()
    while node.sim_now() == 0.0 and time.monotonic() - t0 < 60:
        rclpy.spin_once(node, timeout_sec=0.1)
    result['clock_wait_wall_s'] = round(time.monotonic() - t0, 2)
    if node.sim_now() == 0.0:
        print(json.dumps({'error': '/clock not received'}))
        return 1

    # 워밍업 후 측정
    node.spin_for_sim(2.0)
    node.counts = {t: 0 for t in TOPICS}
    sim_dt, wall_dt = node.spin_for_sim(10.0)
    result['measure'] = {'sim_s': round(sim_dt, 2), 'wall_s': round(wall_dt, 2),
                         'rtf': round(sim_dt / wall_dt, 3)}
    result['rate_hz_per_sim_s'] = {t: round(c / sim_dt, 1) for t, c in node.counts.items()}

    scan = node.last.get('/scan')
    if scan:
        front = [r for i, r in enumerate(scan.ranges)
                 if abs(scan.angle_min + i * scan.angle_increment) < 0.05 and math.isfinite(r)]
        result['scan'] = {'frame_id': scan.header.frame_id, 'n': len(scan.ranges),
                          'front_range_m': round(min(front), 3) if front else None}
    img = node.last.get('/camera/image_raw')
    if img:
        result['image'] = {'frame_id': img.header.frame_id, 'w': img.width, 'h': img.height,
                           'encoding': img.encoding}
    imu = node.last.get('/imu')
    if imu:
        result['imu'] = {'frame_id': imu.header.frame_id,
                         'acc_z': round(imu.linear_acceleration.z, 3)}
    js = node.last.get('/joint_states')
    if js:
        result['joint_states'] = list(js.name)

    # 2) 제어기 반응: cmd_vel 타입을 그래프에서 확인 후 0.3 m/s로 3초 전진
    #    (cmd_vel_timeout 0.5 s 동안 마지막 명령이 유지되므로 실제 이동은 약 1.05 m)
    types = dict(node.get_topic_names_and_types()).get(CMD_TOPIC, [])
    stamped = 'geometry_msgs/msg/TwistStamped' in types
    result['cmd_vel_type'] = types
    pub = node.create_publisher(TwistStamped if stamped else Twist, CMD_TOPIC, 10)

    odom0 = node.last.get('/diff_drive_controller/odom')
    x0 = odom0.pose.pose.position.x if odom0 else None
    start = node.sim_now()
    while node.sim_now() - start < 3.0:
        if stamped:
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.twist.linear.x = 0.3
        else:
            msg = Twist()
            msg.linear.x = 0.3
        pub.publish(msg)
        node.spin_for_sim(0.05)
    node.spin_for_sim(1.0)  # 타임아웃으로 정지할 때까지
    odom1 = node.last.get('/diff_drive_controller/odom')
    if odom1 and x0 is not None:
        result['drive'] = {'cmd': '0.3 m/s x 3 s (sim) + 0.5 s timeout', 'expected_m': 1.05,
                           'odom_dx_m': round(odom1.pose.pose.position.x - x0, 3)}
    scan = node.last.get('/scan')
    if scan:
        front = [r for i, r in enumerate(scan.ranges)
                 if abs(scan.angle_min + i * scan.angle_increment) < 0.05 and math.isfinite(r)]
        result.setdefault('scan', {})['front_range_after_drive_m'] = (
            round(min(front), 3) if front else None)

    # 3) TF: odom → base_link → 센서
    tf = {}
    for parent, child in (('odom', 'base_footprint'), ('base_footprint', 'base_link'),
                          ('base_link', 'lidar_link'),
                          ('base_link', 'camera_link'), ('base_link', 'imu_link')):
        try:
            node.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            tf[f'{parent}->{child}'] = True
        except Exception as e:  # noqa: BLE001
            tf[f'{parent}->{child}'] = type(e).__name__
    result['tf'] = tf

    print(json.dumps(result, indent=2, ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
