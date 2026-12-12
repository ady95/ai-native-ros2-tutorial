#!/usr/bin/env python3
"""Checks against a running sim.launch.py. All timing is in simulation time.

usage: sim_check.py topics|drive      (prints details, exits 1 on failure)
Also imported by test_sim.py.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

BOX_FRONT_X = 1.75
LIDAR_X = 0.15


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Checker(Node):
    def __init__(self):
        super().__init__('sim_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.sim_now = 0.0
        self.stamps = {}
        self.frames = {}
        self.last = {}
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        for name, typ, topic in [('scan', LaserScan, '/scan'), ('imu', Imu, '/imu'),
                                 ('image', Image, '/camera/image_raw'),
                                 ('info', CameraInfo, '/camera/camera_info'),
                                 ('odom', Odometry, '/odom'),
                                 ('joint', JointState, '/joint_states')]:
            self.create_subscription(typ, topic, lambda m, n=name: self._msg(n, m),
                                     reliable if name == 'odom' else qos_profile_sensor_data)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_clock(self, m):
        self.sim_now = m.clock.sec + m.clock.nanosec * 1e-9

    def _msg(self, name, m):
        self.stamps.setdefault(name, []).append(self.sim_now)
        self.last[name] = m
        if hasattr(m, 'header'):
            self.frames[name] = m.header.frame_id

    def wait_until(self, pred, wall_timeout, what):
        end = time.monotonic() + wall_timeout
        while not pred():
            if time.monotonic() > end:
                raise TimeoutError(f'timed out waiting for {what}')
            rclpy.spin_once(self, timeout_sec=0.1)

    def spin_sim(self, seconds, wall_limit=None):
        wall_limit = wall_limit or max(30.0, seconds * 10.0)
        start, end = self.sim_now, time.monotonic() + wall_limit
        while self.sim_now - start < seconds:
            if time.monotonic() > end:
                raise TimeoutError(f'sim time did not advance {seconds}s within {wall_limit}s')
            rclpy.spin_once(self, timeout_sec=0.05)

    def cmd(self, vx):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = vx
        self.pub.publish(m)

    def lookup(self, target, source):
        return self.tf_buffer.lookup_transform(target, source, Time(), Duration(seconds=3))


def front_range(scan):
    idx = round((0.0 - scan.angle_min) / scan.angle_increment)
    vals = [scan.ranges[(idx + k) % len(scan.ranges)] for k in (-1, 0, 1)]
    return min(v for v in vals if math.isfinite(v))


def wait_for_sim(n, wall_timeout=120.0):
    n.wait_until(lambda: n.sim_now > 0.0 and all(k in n.last for k in
                                                 ('scan', 'imu', 'image', 'info', 'odom')),
                 wall_timeout, '/clock and all sensor/odom topics')


def check_topics(n):
    """Return a list of failure strings (empty = all good)."""
    fails = []

    def expect(cond, msg):
        print(('OK  ' if cond else 'BAD ') + msg)
        if not cond:
            fails.append(msg)

    wait_for_sim(n)
    n.spin_sim(5.0)
    t0, t1 = n.sim_now - 4.0, n.sim_now
    for name, want in [('scan', 10), ('image', 15), ('imu', 100), ('odom', None), ('joint', None)]:
        hz = len([t for t in n.stamps.get(name, []) if t0 <= t <= t1]) / 4.0
        good = hz > 0 if want is None else abs(hz - want) <= 0.1 * want
        expect(good, f'{name} rate {hz:.1f} Hz sim-time (want {want})')

    s = n.last['scan']
    expect(len(s.ranges) >= 180, f'scan has {len(s.ranges)} points (>=180)')
    expect(s.angle_max - s.angle_min >= 2 * math.pi - 2 * s.angle_increment,
           f'scan covers 360 deg ({s.angle_min:.3f}..{s.angle_max:.3f})')
    expect(s.range_max >= 5 and s.range_min <= 0.2, f'scan range [{s.range_min:.2f}, {s.range_max}]')
    img = n.last['image']
    expect((img.width, img.height) == (640, 480), f'camera {img.width}x{img.height}')
    o = n.last['odom']
    expect(o.header.frame_id == 'odom' and o.child_frame_id == 'base_footprint',
           f'odom frames {o.header.frame_id} -> {o.child_frame_id}')

    a = n.last['imu'].linear_acceleration
    pitch = math.degrees(math.atan2(a.x, a.z))
    roll = math.degrees(math.atan2(a.y, a.z))
    expect(abs(pitch) < 2.0 and abs(roll) < 2.0,
           f'robot level at rest: pitch {pitch:.2f} deg, roll {roll:.2f} deg (IMU gravity)')

    rng = front_range(s)
    expect(abs(rng - (BOX_FRONT_X - LIDAR_X)) < 0.03,
           f'front lidar range at rest {rng:.3f} m (box face {BOX_FRONT_X} - lidar x {LIDAR_X})')

    for name in ('scan', 'imu', 'image', 'info'):
        fr = n.frames[name]
        try:
            n.lookup('odom', fr)
            expect(True, f'TF odom -> {fr} ({name})')
        except Exception as e:  # noqa: BLE001
            expect(False, f'TF odom -> {fr} ({name}): {e}')
    for a, b in [('base_footprint', 'base_link'), ('base_link', 'left_wheel_link'),
                 ('base_link', 'right_wheel_link')]:
        try:
            n.lookup(a, b)
            expect(True, f'TF {a} -> {b}')
        except Exception as e:  # noqa: BLE001
            expect(False, f'TF {a} -> {b}: {e}')
    try:
        t = n.lookup('base_link', n.frames['scan']).transform.translation
        expect(abs(t.x - LIDAR_X) < 1e-3 and abs(t.y) < 1e-3,
               f'lidar at x={t.x:.3f} y={t.y:.3f} in base_link (want x={LIDAR_X})')
    except Exception as e:  # noqa: BLE001
        expect(False, f'TF base_link -> lidar: {e}')
    return fails


def check_drive(n):
    """0.3 m/s for 3 s sim time, then stop. Return a list of failure strings."""
    wait_for_sim(n)
    n.wait_until(lambda: n.pub.get_subscription_count() > 0, 30.0, '/cmd_vel subscriber')
    n.spin_sim(1.0)
    o0, r0 = n.last['odom'].pose.pose, front_range(n.last['scan'])
    x0, y0, yaw0 = o0.position.x, o0.position.y, yaw_of(o0.orientation)
    t_start = n.sim_now
    while n.sim_now - t_start < 3.0:
        n.cmd(0.3)
        n.spin_sim(0.05)
    n.cmd(0.0)
    t_stop = n.sim_now
    n.spin_sim(1.0)
    o2, r2 = n.last['odom'].pose.pose, front_range(n.last['scan'])
    n.spin_sim(1.0)
    o3 = n.last['odom'].pose.pose

    dx, dy = o2.position.x - x0, o2.position.y - y0
    dyaw_rad = yaw_of(o2.orientation) - yaw0
    dyaw = abs(math.degrees(math.atan2(math.sin(dyaw_rad), math.cos(dyaw_rad))))
    dscan = r0 - r2
    drift = math.hypot(o3.position.x - o2.position.x, o3.position.y - o2.position.y)

    fails = []

    def expect(cond, msg):
        print(('OK  ' if cond else 'BAD ') + msg)
        if not cond:
            fails.append(msg)

    print(f'commanded {t_stop - t_start:.2f} s sim time')
    expect(0.75 <= dx <= 1.05, f'odom forward {dx:.3f} m (0.75..1.05)')
    expect(abs(dy) < 0.05, f'odom lateral {dy:.4f} m (<0.05)')
    expect(dyaw < 5.0, f'odom yaw change {dyaw:.2f} deg (<5)')
    expect(abs(dscan - dx) < 0.05,
           f'lidar front decrease {dscan:.3f} m vs odom {dx:.3f} m (diff {abs(dscan - dx):.4f} <0.05)')
    expect(drift < 0.005, f'motion in 2nd second after stop {drift * 1000:.2f} mm (stopped within 1 s)')
    return fails


def main():
    rclpy.init()
    n = Checker()
    mode = sys.argv[1] if len(sys.argv) > 1 else 'topics'
    fails = check_topics(n) if mode == 'topics' else check_drive(n)
    print('RESULT:', 'FAIL' if fails else 'PASS')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
