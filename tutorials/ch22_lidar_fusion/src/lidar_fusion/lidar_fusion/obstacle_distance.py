"""LaserScan에서 지정한 방향 구간의 최소 거리를 재어 발행한다.

발행: obstacle/distance (std_msgs/Float32, 유효 값이 없으면 inf)
      obstacle/zone     (std_msgs/String, CLEAR·WARN·STOP. 바뀔 때만 발행, 늦게 붙어도 마지막 값을 받는다)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from lidar_fusion.scan_math import sector_min, zone


class ObstacleDistance(Node):
    def __init__(self):
        super().__init__('obstacle_distance')
        self.declare_parameter('sector_center_deg', 0.0)
        self.declare_parameter('sector_width_deg', 30.0)
        self.declare_parameter('warn_distance', 0.5)
        self.declare_parameter('stop_distance', 0.3)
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
             ('sector_center_deg', 'sector_width_deg', 'warn_distance', 'stop_distance')}
        d, _ = sector_min(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                          math.radians(p['sector_center_deg']), math.radians(p['sector_width_deg']))
        self.dist_pub.publish(Float32(data=d if d is not None else math.inf))
        z = zone(d, p['warn_distance'], p['stop_distance'])
        if z != self.zone:
            self.zone = z
            self.zone_pub.publish(String(data=z))
            self.get_logger().info(f'zone {z} (distance {d})')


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
