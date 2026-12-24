"""LaserScan에서 지정한 방향 구간의 최소 거리를 재어 발행한다.

발행: obstacle/distance (std_msgs/Float32, 유효 값이 없으면 inf)
      obstacle/zone     (std_msgs/String, CLEAR·WARN·STOP. 바뀔 때만 발행, 늦게 붙어도 마지막 값을 받는다)
구역은 가까운 빔 zone_beams개로 판정하고, 빠져나올 때는 release_margin만큼 더 멀어져야 한다(22-4).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from lidar_fusion.scan_math import next_zone, sector_kth, sector_min


class ObstacleDistance(Node):
    def __init__(self):
        super().__init__('obstacle_distance')
        self.declare_parameter('sector_center_deg', 0.0)
        self.declare_parameter('sector_width_deg', 30.0)
        self.declare_parameter('warn_distance', 0.5)
        self.declare_parameter('stop_distance', 0.3)
        self.declare_parameter('release_margin', 0.05)   # 구역을 빠져나올 때 더 멀어져야 하는 거리(m)
        # 이만큼의 빔이 경계 안에 있어야 그 구역으로 본다. 늘리면 튀는 빔은 거르지만 가는 장애물을 놓친다
        self.declare_parameter('zone_beams', 1)
        # STOP에서 유효한 빔이 모두 사라지면 STOP을 유지한다. 빈 공간에서 풀리지 않으면 false로 바꿔 푼다
        self.declare_parameter('hold_stop_blind', True)
        self.zone = None
        self.dist_pub = self.create_publisher(Float32, 'obstacle/distance', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.zone_pub = self.create_publisher(String, 'obstacle/zone', latched)
        # 센서용 QoS(BEST_EFFORT)로 받는다. 실제 LiDAR 드라이버는 BEST_EFFORT로 내는 경우가 많고,
        # Gazebo 브리지처럼 RELIABLE로 내는 발행자와도 연결된다(10-2)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, s):
        # 파라미터를 스캔마다 읽어 ros2 param set으로 바꾼 값이 바로 반영되게 한다
        p = {name: self.get_parameter(name).value for name in
             ('sector_center_deg', 'sector_width_deg', 'warn_distance', 'stop_distance',
              'release_margin', 'zone_beams', 'hold_stop_blind')}
        sector = (s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                  math.radians(p['sector_center_deg']), math.radians(p['sector_width_deg']))
        d, _ = sector_min(*sector)
        self.dist_pub.publish(Float32(data=d if d is not None else math.inf))
        dz = sector_kth(*sector, k=max(1, p['zone_beams']))
        z = next_zone(self.zone, dz, p['warn_distance'], p['stop_distance'], p['release_margin'],
                      p['hold_stop_blind'])
        if z != self.zone:
            self.zone = z
            self.zone_pub.publish(String(data=z))
            self.get_logger().info(f'zone {z} (distance {d}, zone distance {dz})')


def main():
    rclpy.init()
    node = ObstacleDistance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 — 종료 신호와 겹치면 RCLError(context is not valid)가 날 수 있다
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
