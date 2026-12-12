"""LiDAR만 보고 벽을 피해 돌아다니는 탐색 주행. Nav2 없이 SLAM 지도를 만들 때 쓴다.

앞이 비면 직진하고, 가까워지면 더 넓은 쪽으로 돈다. 일정 시간마다 /map의 확인된 칸 수를 기록한다.
사용법: ros2 run map_lab wander --ros-args -p use_sim_time:=true -p duration:=180.0
"""
import json
import math

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def sector(scan, center_deg, width_deg):
    """center 방향 ±width/2 안의 최소 거리. 유효 값이 없으면 최대 거리."""
    best = scan.range_max
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < scan.range_min:
            continue
        a = math.degrees(scan.angle_min + i * scan.angle_increment)
        d = (a - center_deg + 180.0) % 360.0 - 180.0
        if abs(d) <= width_deg / 2:
            best = min(best, r)
    return best


def decide(front, left, right, clear=0.6, v=0.2, w=0.8):
    """(선속도, 각속도). 앞이 막히면 제자리에서 넓은 쪽으로 돈다."""
    if front > clear:
        # 직진하면서 벽에 너무 붙지 않도록 살짝 넓은 쪽으로 튼다
        return v, 0.3 * (left - right) / max(left + right, 1e-6)
    return 0.0, w if left >= right else -w


class Wander(Node):
    def __init__(self):
        super().__init__('wander')
        # duration:=180처럼 정수로 줘도 받도록 동적 타입을 허용한다(09-1의 정수·실수 함정)
        anytype = ParameterDescriptor(dynamic_typing=True)
        self.duration = float(self.declare_parameter('duration', 180.0, anytype).value)
        self.log_every = float(self.declare_parameter('log_every', 20.0, anytype).value)
        self.scan = None
        self.map_info = None
        self.known = 0
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def on_scan(self, msg):
        self.scan = msg

    def on_map(self, msg):
        self.map_info = msg.info
        self.known = sum(1 for c in msg.data if c != -1)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def send(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = v, w
        self.pub.publish(m)


def main():
    rclpy.init()
    n = Wander()
    while n.scan is None or n.now() == 0.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    out = {'start_map_pose': None, 'log': []}
    try:
        t = n.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    except Exception:  # noqa: BLE001 — 아직 map이 없으면 잠시 기다린다
        t = None
        end = n.now() + 5.0
        while t is None and n.now() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
            try:
                t = n.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            except Exception:  # noqa: BLE001
                pass
    if t is not None:
        out['start_map_pose'] = [round(t.transform.translation.x, 3),
                                 round(t.transform.translation.y, 3)]
    t0 = n.now()
    next_log = t0
    while n.now() - t0 < n.duration:
        s = n.scan
        v, w = decide(sector(s, 0, 50), sector(s, 60, 60), sector(s, -60, 60))
        n.send(v, w)
        if n.now() >= next_log:
            res = n.map_info.resolution if n.map_info else 0.05
            out['log'].append({'sim_s': round(n.now() - t0), 'known_m2': round(n.known * res * res, 2),
                               'map_cells': [n.map_info.width, n.map_info.height]
                               if n.map_info else None})
            next_log += n.log_every
        rclpy.spin_once(n, timeout_sec=0.05)
    for _ in range(20):   # TurtleBot3 Gazebo는 마지막 속도를 유지하므로 정지 명령을 확실히 보낸다
        n.send(0.0, 0.0)
        rclpy.spin_once(n, timeout_sec=0.05)
    print(json.dumps(out, ensure_ascii=False))
    n.destroy_node()
    rclpy.try_shutdown()
