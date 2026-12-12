#!/usr/bin/env python3
"""프로젝트 1 자동 점검: 실행 중인 로봇을 계약(REQUIREMENTS.md)대로 관찰해 JSON으로 판정한다.

평가 대상 코드를 import하지 않고 토픽과 TF만 본다.
사용법: python3 check_diffbot.py [--cmd-topic /cmd_vel] [--odom-topic /odom]
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

BOX_FRONT_X = 1.75  # 월드 계약: 상자 앞면


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self, args):
        super().__init__('diffbot_check',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.topics = {'/clock': Clock, '/scan': LaserScan, '/imu': Imu,
                       '/camera/image_raw': Image, '/camera/camera_info': CameraInfo,
                       args.odom_topic: Odometry, '/joint_states': JointState}
        self.odom_topic = args.odom_topic
        self.counts = {t: 0 for t in self.topics}
        self.last = {}
        for topic, typ in self.topics.items():
            qos = qos_profile_sensor_data if typ in (LaserScan, Imu, Image, CameraInfo) else 10
            self.create_subscription(typ, topic, self._cb(topic), qos)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self._cb('/robot_description'),
                                 latched)
        self.pub = self.create_publisher(TwistStamped, args.cmd_topic, 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

    def _cb(self, topic):
        def cb(msg):
            if topic in self.counts:
                self.counts[topic] += 1
            self.last[topic] = msg
        return cb

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def spin_sim(self, sec, during=None, wall_limit=60.0):
        end, w0 = self.now() + sec, time.monotonic()
        while self.now() < end and time.monotonic() - w0 < wall_limit:
            if during:
                during()
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, v):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x = v
        self.pub.publish(m)

    def front_range(self):
        s = self.last['/scan']
        vals = [r for i, r in enumerate(s.ranges)
                if abs(math.remainder(s.angle_min + i * s.angle_increment, 2 * math.pi)) < 0.02
                and math.isfinite(r)]
        return min(vals) if vals else None

    def lookup(self, parent, child):
        try:
            return self.tf.lookup_transform(parent, child, Time())
        except Exception as e:  # noqa: BLE001
            return type(e).__name__


def item(ok, **detail):
    return {'pass': bool(ok), **detail}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cmd-topic', default='/cmd_vel')
    ap.add_argument('--odom-topic', default='/odom')
    args = ap.parse_args()
    rclpy.init()
    n = Check(args)
    res = {}

    # 1) 준비: 모든 토픽이 들어올 때까지 (최대 90 s)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 90:
        rclpy.spin_once(n, timeout_sec=0.1)
        if all(n.counts.values()) and '/robot_description' in n.last:
            break
    missing = [t for t, c in n.counts.items() if c == 0]
    if '/robot_description' not in n.last:
        missing.append('/robot_description')
    res['ready'] = item(not missing, wall_s=round(time.monotonic() - t0, 1), missing=missing)
    if missing:
        print(json.dumps(res, indent=2, ensure_ascii=False))
        return

    # 2) 주기 (시뮬레이션 10 s)
    n.spin_sim(2.0)
    base = dict(n.counts)
    s0, w0 = n.now(), time.monotonic()
    n.spin_sim(10.0)
    sim_dt, wall_dt = n.now() - s0, time.monotonic() - w0
    hz = {t: round((n.counts[t] - base[t]) / sim_dt, 1) for t in n.topics}
    img, scan = n.last['/camera/image_raw'], n.last['/scan']
    rate_ok = (8 <= hz['/scan'] <= 12 and 80 <= hz['/imu'] <= 120
               and 12 <= hz['/camera/image_raw'] <= 18 and hz[n.odom_topic] >= 20
               and (img.width, img.height) == (640, 480))
    res['rates'] = item(rate_ok, hz=hz, rtf=round(sim_dt / wall_dt, 3),
                        image=[img.width, img.height])
    span = scan.angle_max - scan.angle_min
    res['lidar_spec'] = item(len(scan.ranges) >= 180 and span > 6.0 and scan.range_max >= 5.0
                             and scan.range_min <= 0.2,
                             samples=len(scan.ranges), span_rad=round(span, 3),
                             range=[round(scan.range_min, 3), round(scan.range_max, 3)])

    # 3) TF: odom → base_footprint → base_link, 센서 frame_id들
    odom = n.last[n.odom_topic]
    frames = {'scan': scan.header.frame_id, 'imu': n.last['/imu'].header.frame_id,
              'camera': img.header.frame_id}
    tf_res = {}
    for a, b in [('odom', 'base_footprint'), ('base_footprint', 'base_link')] + \
            [('base_link', f) for f in frames.values()]:
        r = n.lookup(a, b)
        tf_res[f'{a}->{b}'] = True if not isinstance(r, str) else r
    odom_frames_ok = (odom.header.frame_id, odom.child_frame_id) == ('odom', 'base_footprint')
    res['tf'] = item(all(v is True for v in tf_res.values()) and odom_frames_ok,
                     lookups=tf_res, sensor_frames=frames,
                     odom_frames=[odom.header.frame_id, odom.child_frame_id])

    # 4) 주행: 0.3 m/s × 3 s(sim) → 0
    p0 = odom.pose.pose
    front0 = n.front_range()
    lidar_tf = n.lookup('base_footprint', frames['scan'])
    lidar_x = lidar_tf.transform.translation.x if not isinstance(lidar_tf, str) else None
    n.spin_sim(3.0, during=lambda: n.send(0.3))
    n.spin_sim(1.0, during=lambda: n.send(0.0))
    p1 = n.last[n.odom_topic].pose.pose
    dx, dy = p1.position.x - p0.position.x, p1.position.y - p0.position.y
    dyaw = math.degrees(abs(math.remainder(yaw_of(p1.orientation) - yaw_of(p0.orientation),
                                           2 * math.pi)))
    res['drive'] = item(0.75 <= dx <= 1.05 and abs(dy) < 0.05 and dyaw < 5,
                        dx=round(dx, 3), dy=round(dy, 3), dyaw_deg=round(dyaw, 2))
    v_after = abs(n.last[n.odom_topic].twist.twist.linear.x)
    res['stop'] = item(v_after < 0.02, v_after=round(v_after, 4))

    # 5) LiDAR: 정면 거리 감소 = 전진 거리, 처음 거리 + 장착 위치 = 상자 앞면
    front1 = n.front_range()
    lid = {'front_before': front0, 'front_after': front1, 'lidar_x': lidar_x}
    ok = None not in (front0, front1, lidar_x)
    if ok:
        lid['drop_minus_dx'] = round((front0 - front1) - dx, 3)
        lid['box_front_x'] = round(front0 + lidar_x, 3)
        ok = abs(lid['drop_minus_dx']) <= 0.05 and abs(lid['box_front_x'] - BOX_FRONT_X) <= 0.05
    res['lidar_drive'] = item(ok, **{k: (round(v, 3) if isinstance(v, float) else v)
                                     for k, v in lid.items()})

    print(json.dumps(res, indent=2, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
